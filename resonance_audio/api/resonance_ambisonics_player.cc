/*
Copyright 2026 Google Inc. All Rights Reserved.

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS-IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/

#include "api/resonance_ambisonics_player.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ambisonics/utils.h"
#include "base/constants_and_types.h"
#include "base/logging.h"

namespace vraudio {

namespace {

const size_t kReadChunkFrames = 1024;
const size_t kMaxCachedFrames = 8192;
const float kSpeedSmoothingTimeSeconds = 0.02f;
const double kTimeToFrameEpsilon = 1.0e-4;

float ClampNonNegative(float value) {
  if (!std::isfinite(value)) {
    return 0.0f;
  }
  return std::max(0.0f, value);
}

uint64_t ClampTimeToFrame(float time_seconds, int sample_rate_hz,
                          uint64_t max_frame) {
  if (!std::isfinite(time_seconds) || time_seconds <= 0.0f) {
    return 0;
  }
  const double frame =
      static_cast<double>(time_seconds) * static_cast<double>(sample_rate_hz);
  if (frame >= static_cast<double>(max_frame)) {
    return max_frame;
  }
  return std::min(static_cast<uint64_t>(std::floor(frame + kTimeToFrameEpsilon)),
                  max_frame);
}

float HermiteInterpolate(float p0, float p1, float p2, float p3, float t) {
  const float t2 = t * t;
  const float t3 = t2 * t;
  return 0.5f * ((2.0f * p1) + (-p0 + p2) * t +
                 (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * t2 +
                 (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * t3);
}

}  // namespace

ResonanceAmbisonicsPlayer::ResonanceAmbisonicsPlayer(
    ResonanceAudioApi* resonance_audio_api, size_t frames_per_buffer,
    int output_sample_rate_hz)
    : resonance_audio_api_(resonance_audio_api),
      frames_per_buffer_(frames_per_buffer),
      output_sample_rate_hz_(output_sample_rate_hz),
      source_id_(ResonanceAudioApi::kInvalidSourceId),
      is_playing_(false),
      rewind_requested_(false),
      start_time_seconds_(0.0f),
      end_time_seconds_(0.0f),
      playback_speed_(1.0f),
      loop_(false),
      volume_(1.0f),
      rotation_x_(0.0f),
      rotation_y_(0.0f),
      rotation_z_(0.0f),
      rotation_w_(1.0f),
      frame_position_(0.0),
      smoothed_playback_speed_(1.0),
      speed_smoothing_initialized_(false),
      cache_start_frame_(0),
      stream_next_frame_(0) {
  DCHECK(resonance_audio_api_);
  DCHECK_GT(frames_per_buffer_, 0U);
  DCHECK_GT(output_sample_rate_hz_, 0);
}

ResonanceAmbisonicsPlayer::~ResonanceAmbisonicsPlayer() { ResetSource(); }

bool ResonanceAmbisonicsPlayer::Load(
    std::unique_ptr<AmbisonicAudioStream> stream) {
  ResetSource();
  stream_.reset();
  stream_info_ = AmbisonicAudioStreamInfo();

  if (stream == nullptr || resonance_audio_api_ == nullptr) {
    return false;
  }

  const AmbisonicAudioStreamInfo& info = stream->info();
  if (info.sample_rate_hz <= 0 || info.total_frames == 0 || !info.seekable ||
      info.num_channels < kNumFirstOrderAmbisonicChannels ||
      info.num_channels > kNumThirdOrderAmbisonicChannels ||
      !IsValidAmbisonicOrder(info.num_channels)) {
    LOG(ERROR) << "Invalid AmbiX stream configuration";
    return false;
  }

  const auto source_id =
      resonance_audio_api_->CreateAmbisonicSource(info.num_channels);
  if (source_id == ResonanceAudioApi::kInvalidSourceId) {
    return false;
  }

  source_id_ = source_id;
  stream_ = std::move(stream);
  stream_info_ = info;
  cached_frames_.assign(stream_info_.num_channels, std::vector<float>());
  read_buffer_.assign(stream_info_.num_channels,
                      std::vector<float>(kReadChunkFrames, 0.0f));
  read_buffer_ptrs_.assign(stream_info_.num_channels, nullptr);
  for (size_t channel = 0; channel < stream_info_.num_channels; ++channel) {
    read_buffer_ptrs_[channel] = read_buffer_[channel].data();
  }
  output_buffer_.assign(stream_info_.num_channels,
                        std::vector<float>(frames_per_buffer_, 0.0f));
  output_buffer_ptrs_.assign(stream_info_.num_channels, nullptr);
  ResetPlaybackPosition(static_cast<double>(GetStartFrame()));
  speed_smoothing_initialized_ = false;
  return true;
}

void ResonanceAmbisonicsPlayer::Play() { is_playing_.store(true); }

void ResonanceAmbisonicsPlayer::Stop() { is_playing_.store(false); }

void ResonanceAmbisonicsPlayer::Rewind() {
  rewind_requested_.store(true, std::memory_order_release);
}

void ResonanceAmbisonicsPlayer::Process(size_t num_frames) {
  if (stream_ == nullptr || source_id_ == ResonanceAudioApi::kInvalidSourceId ||
      num_frames == 0) {
    return;
  }

  const uint64_t start_frame = GetStartFrame();
  const uint64_t end_frame = GetEndFrame();
  if (end_frame <= start_frame) {
    return;
  }

  if (rewind_requested_.exchange(false, std::memory_order_acq_rel) ||
      frame_position_ < static_cast<double>(start_frame) ||
      frame_position_ >= static_cast<double>(end_frame)) {
    ResetPlaybackPosition(static_cast<double>(start_frame));
  }

  if (!is_playing_.load()) {
    return;
  }

  EnsureOutputBuffers(num_frames);
  for (size_t channel = 0; channel < stream_info_.num_channels; ++channel) {
    std::fill(output_buffer_[channel].begin(), output_buffer_[channel].end(),
              0.0f);
  }

  if (!RenderNextBuffer(num_frames)) {
    return;
  }

  for (size_t channel = 0; channel < stream_info_.num_channels; ++channel) {
    output_buffer_ptrs_[channel] = output_buffer_[channel].data();
  }

  resonance_audio_api_->SetSourceRotation(
      source_id_, rotation_x_.load(), rotation_y_.load(), rotation_z_.load(),
      rotation_w_.load());
  resonance_audio_api_->SetSourceVolume(source_id_,
                                        ClampNonNegative(volume_.load()));
  resonance_audio_api_->SetPlanarBuffer(
      source_id_, output_buffer_ptrs_.data(), stream_info_.num_channels,
      num_frames);

  const uint64_t oldest_needed =
      ResolveFrameIndex(static_cast<int64_t>(std::floor(frame_position_)) - 2);
  DropCachedFramesBefore(oldest_needed);
}

void ResonanceAmbisonicsPlayer::SetStartTime(float start_time_seconds) {
  start_time_seconds_.store(ClampNonNegative(start_time_seconds));
}

void ResonanceAmbisonicsPlayer::SetEndTime(float end_time_seconds) {
  end_time_seconds_.store(ClampNonNegative(end_time_seconds));
}

void ResonanceAmbisonicsPlayer::SetPlaybackSpeed(float playback_speed) {
  playback_speed_.store(ClampNonNegative(playback_speed));
}

void ResonanceAmbisonicsPlayer::SetLoop(bool loop) { loop_.store(loop); }

void ResonanceAmbisonicsPlayer::SetVolume(float volume) {
  volume_.store(ClampNonNegative(volume));
}

void ResonanceAmbisonicsPlayer::SetRotation(float x, float y, float z,
                                            float w) {
  rotation_x_.store(x);
  rotation_y_.store(y);
  rotation_z_.store(z);
  rotation_w_.store(w);
}

float ResonanceAmbisonicsPlayer::duration() const {
  if (stream_info_.sample_rate_hz <= 0) {
    return 0.0f;
  }
  return static_cast<float>(
      static_cast<double>(stream_info_.total_frames) /
      static_cast<double>(stream_info_.sample_rate_hz));
}

int ResonanceAmbisonicsPlayer::sample_rate_hz() const {
  return stream_info_.sample_rate_hz;
}

size_t ResonanceAmbisonicsPlayer::num_channels() const {
  return stream_info_.num_channels;
}

void ResonanceAmbisonicsPlayer::ResetSource() {
  is_playing_.store(false);
  if (resonance_audio_api_ != nullptr &&
      source_id_ != ResonanceAudioApi::kInvalidSourceId) {
    resonance_audio_api_->DestroySource(source_id_);
  }
  source_id_ = ResonanceAudioApi::kInvalidSourceId;
}

void ResonanceAmbisonicsPlayer::ResetPlaybackPosition(double frame_position) {
  frame_position_ = frame_position;
  const uint64_t seek_frame = ResolveFrameIndex(
      static_cast<int64_t>(std::floor(frame_position_)));
  SeekStream(seek_frame);
}

void ResonanceAmbisonicsPlayer::EnsureOutputBuffers(size_t num_frames) {
  if (output_buffer_.size() != stream_info_.num_channels) {
    output_buffer_.assign(stream_info_.num_channels, std::vector<float>());
  }
  for (size_t channel = 0; channel < stream_info_.num_channels; ++channel) {
    output_buffer_[channel].resize(num_frames);
  }
  output_buffer_ptrs_.resize(stream_info_.num_channels);
}

bool ResonanceAmbisonicsPlayer::RenderNextBuffer(size_t num_frames) {
  bool rendered_audio = false;
  const uint64_t start_frame = GetStartFrame();
  const uint64_t end_frame = GetEndFrame();
  const double end_frame_double = static_cast<double>(end_frame);

  for (size_t frame = 0; frame < num_frames; ++frame) {
    if (frame_position_ >= end_frame_double) {
      if (loop_.load()) {
        const double loop_length =
            static_cast<double>(end_frame - start_frame);
        frame_position_ =
            static_cast<double>(start_frame) +
            std::fmod(frame_position_ - static_cast<double>(start_frame),
                      loop_length);
      } else {
        is_playing_.store(false);
        break;
      }
    }

    for (size_t channel = 0; channel < stream_info_.num_channels; ++channel) {
      output_buffer_[channel][frame] =
          GetInterpolatedSample(channel, frame_position_);
    }
    rendered_audio = true;

    const double playback_speed =
        SmoothPlaybackSpeed(playback_speed_.load(std::memory_order_acquire));
    const double source_frames_per_output_frame =
        playback_speed * static_cast<double>(stream_info_.sample_rate_hz) /
        static_cast<double>(output_sample_rate_hz_);
    frame_position_ += source_frames_per_output_frame;
  }
  return rendered_audio;
}

float ResonanceAmbisonicsPlayer::GetInterpolatedSample(
    size_t channel, double frame_position) {
  const int64_t base_frame =
      static_cast<int64_t>(std::floor(frame_position));
  const float fraction =
      static_cast<float>(frame_position - static_cast<double>(base_frame));
  const float p0 = GetSample(channel, base_frame - 1);
  const float p1 = GetSample(channel, base_frame);
  const float p2 = GetSample(channel, base_frame + 1);
  const float p3 = GetSample(channel, base_frame + 2);
  return HermiteInterpolate(p0, p1, p2, p3, fraction);
}

float ResonanceAmbisonicsPlayer::GetSample(size_t channel,
                                           int64_t frame_index) {
  DCHECK_LT(channel, stream_info_.num_channels);
  const uint64_t resolved_frame = ResolveFrameIndex(frame_index);
  if (!EnsureFrameCached(resolved_frame)) {
    return 0.0f;
  }
  const size_t cache_index =
      static_cast<size_t>(resolved_frame - cache_start_frame_);
  if (cache_index >= cached_frames_[channel].size()) {
    return 0.0f;
  }
  return cached_frames_[channel][cache_index];
}

bool ResonanceAmbisonicsPlayer::EnsureFrameCached(uint64_t frame_index) {
  if (cached_frames_.empty() || frame_index < cache_start_frame_) {
    SeekStream(frame_index);
  }
  while (frame_index >= stream_next_frame_) {
    if (!ReadMoreFrames()) {
      return false;
    }
  }
  return true;
}

bool ResonanceAmbisonicsPlayer::ReadMoreFrames() {
  if (stream_ == nullptr) {
    return false;
  }
  const size_t frames_read =
      stream_->ReadPlanar(read_buffer_ptrs_.data(), kReadChunkFrames);
  if (frames_read == 0) {
    return false;
  }
  for (size_t channel = 0; channel < stream_info_.num_channels; ++channel) {
    cached_frames_[channel].insert(cached_frames_[channel].end(),
                                   read_buffer_[channel].begin(),
                                   read_buffer_[channel].begin() + frames_read);
  }
  stream_next_frame_ += frames_read;
  return true;
}

void ResonanceAmbisonicsPlayer::SeekStream(uint64_t frame_index) {
  if (stream_ == nullptr || !stream_->Seek(frame_index)) {
    return;
  }
  cache_start_frame_ = frame_index;
  stream_next_frame_ = frame_index;
  for (size_t channel = 0; channel < cached_frames_.size(); ++channel) {
    cached_frames_[channel].clear();
  }
}

uint64_t ResonanceAmbisonicsPlayer::ResolveFrameIndex(
    int64_t frame_index) const {
  const uint64_t start_frame = GetStartFrame();
  const uint64_t end_frame = GetEndFrame();
  if (end_frame <= start_frame) {
    return start_frame;
  }

  const int64_t start = static_cast<int64_t>(start_frame);
  const int64_t end = static_cast<int64_t>(end_frame);
  if (loop_.load()) {
    const int64_t loop_length = end - start;
    int64_t wrapped = (frame_index - start) % loop_length;
    if (wrapped < 0) {
      wrapped += loop_length;
    }
    return static_cast<uint64_t>(start + wrapped);
  }
  if (frame_index < start) {
    return start_frame;
  }
  if (frame_index >= end) {
    return end_frame - 1;
  }
  return static_cast<uint64_t>(frame_index);
}

void ResonanceAmbisonicsPlayer::DropCachedFramesBefore(uint64_t frame_index) {
  if (cached_frames_.empty() || frame_index <= cache_start_frame_) {
    return;
  }
  const uint64_t cached_count = stream_next_frame_ - cache_start_frame_;
  if (cached_count <= kMaxCachedFrames) {
    return;
  }
  const uint64_t frames_to_drop =
      std::min(frame_index - cache_start_frame_, cached_count);
  if (frames_to_drop == 0 ||
      frames_to_drop >
          static_cast<uint64_t>(std::numeric_limits<size_t>::max())) {
    return;
  }
  const size_t count = static_cast<size_t>(frames_to_drop);
  for (size_t channel = 0; channel < cached_frames_.size(); ++channel) {
    if (count >= cached_frames_[channel].size()) {
      cached_frames_[channel].clear();
    } else {
      cached_frames_[channel].erase(cached_frames_[channel].begin(),
                                    cached_frames_[channel].begin() + count);
    }
  }
  cache_start_frame_ += frames_to_drop;
}

uint64_t ResonanceAmbisonicsPlayer::GetStartFrame() const {
  return ClampTimeToFrame(start_time_seconds_.load(), stream_info_.sample_rate_hz,
                          stream_info_.total_frames);
}

uint64_t ResonanceAmbisonicsPlayer::GetEndFrame() const {
  const float end_time_seconds = end_time_seconds_.load();
  if (!std::isfinite(end_time_seconds) || end_time_seconds <= 0.0f) {
    return stream_info_.total_frames;
  }
  const uint64_t end_frame =
      ClampTimeToFrame(end_time_seconds, stream_info_.sample_rate_hz,
                       stream_info_.total_frames);
  return end_frame == 0 ? stream_info_.total_frames : end_frame;
}

double ResonanceAmbisonicsPlayer::SmoothPlaybackSpeed(float target_speed) {
  target_speed = ClampNonNegative(target_speed);
  if (!speed_smoothing_initialized_) {
    smoothed_playback_speed_ = target_speed;
    speed_smoothing_initialized_ = true;
    return smoothed_playback_speed_;
  }
  const double coefficient =
      1.0 - std::exp(-1.0 / (kSpeedSmoothingTimeSeconds *
                             static_cast<double>(output_sample_rate_hz_)));
  smoothed_playback_speed_ +=
      (static_cast<double>(target_speed) - smoothed_playback_speed_) *
      coefficient;
  return smoothed_playback_speed_;
}

}  // namespace vraudio
