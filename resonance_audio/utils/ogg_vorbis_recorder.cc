/*
Copyright 2018 Google Inc. All Rights Reserved.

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

#include "utils/ogg_vorbis_recorder.h"

#include <algorithm>
#include <chrono>

#include "base/logging.h"
#include "utils/planar_interleaved_conversion.h"

namespace vraudio {

OggVorbisRecorder::OggVorbisRecorder(int sample_rate_hz, size_t num_channels,
                                     size_t num_frames,
                                     size_t ring_buffer_capacity,
                                     const std::string& file_path,
                                     bool seamless,
                                     size_t crossfade_num_buffers)
    : sample_rate_hz_(sample_rate_hz),
      num_channels_(num_channels),
      num_frames_(num_frames),
      ring_buffer_capacity_(ring_buffer_capacity),
      file_path_(file_path),
      seamless_(seamless),
      crossfade_num_buffers_(crossfade_num_buffers),
      write_counter_(0),
      read_counter_(0),
      active_input_writers_(0),
      accepting_input_(false),
      worker_finished_(true),
      worker_result_(false),
      status_(static_cast<int>(StatusCode::kOk)),
      dropped_buffer_count_(0),
      overflowed_(false),
      temp_data_channel_ptrs_(num_channels),
      worker_buffer_(num_channels_, num_frames_),
      num_processed_buffers_(0),
      crossfader_(num_frames_),
      crossfade_buffer_(num_channels_, num_frames_) {
  DCHECK_GT(sample_rate_hz_, 0);
  DCHECK_NE(num_channels_, 0U);
  DCHECK_NE(num_frames_, 0U);
  CHECK_NE(ring_buffer_capacity_, 0U);

  ring_buffers_.reserve(ring_buffer_capacity_);
  for (size_t i = 0; i < ring_buffer_capacity_; ++i) {
    ring_buffers_.emplace_back(
        new AudioBuffer(num_channels_, num_frames_));
  }
}

OggVorbisRecorder::~OggVorbisRecorder() { Reset(); }

bool OggVorbisRecorder::Start(float quality) {
  if (worker_thread_.joinable() || accepting_input_.load()) {
    status_.store(static_cast<int>(StatusCode::kInvalidState));
    return false;
  }

  write_counter_.store(0);
  read_counter_.store(0);
  active_input_writers_.store(0);
  dropped_buffer_count_.store(0);
  overflowed_.store(false);
  worker_finished_.store(false);
  worker_result_.store(false);
  first_buffers_.clear();
  tail_buffers_.clear();
  num_processed_buffers_ = 0;

  if (!encoder_.InitializeForFile(
          file_path_, num_channels_, sample_rate_hz_,
          VorbisStreamEncoder::EncodingMode::kVariableBitRate, 0 /* bitrate */,
          quality)) {
    LOG(WARNING) << "Cannot initialize file to record: " << file_path_;
    worker_finished_.store(true);
    status_.store(static_cast<int>(StatusCode::kFileOpenFailed));
    return false;
  }

  accepting_input_.store(true, std::memory_order_release);
  status_.store(static_cast<int>(StatusCode::kRecording));
  worker_thread_ = std::thread(&OggVorbisRecorder::WorkerLoop, this);
  return true;
}

void OggVorbisRecorder::AddInput(const AudioBuffer* input_buffer) {
  if (!accepting_input_.load(std::memory_order_acquire)) {
    return;
  }

  active_input_writers_.fetch_add(1, std::memory_order_acq_rel);
  if (!accepting_input_.load(std::memory_order_acquire)) {
    active_input_writers_.fetch_sub(1, std::memory_order_acq_rel);
    return;
  }

  const size_t write_counter = write_counter_.load(std::memory_order_relaxed);
  const size_t read_counter = read_counter_.load(std::memory_order_acquire);
  if (write_counter - read_counter >= ring_buffer_capacity_) {
    dropped_buffer_count_.fetch_add(1, std::memory_order_relaxed);
    overflowed_.store(true, std::memory_order_release);
    status_.store(static_cast<int>(StatusCode::kOverflow));
    active_input_writers_.fetch_sub(1, std::memory_order_acq_rel);
    return;
  }

  auto* const ring_buffer =
      ring_buffers_[write_counter % ring_buffer_capacity_].get();
  CopyInputToRingBuffer(input_buffer, ring_buffer);
  write_counter_.store(write_counter + 1, std::memory_order_release);
  active_input_writers_.fetch_sub(1, std::memory_order_acq_rel);
}

void OggVorbisRecorder::Stop() {
  accepting_input_.store(false, std::memory_order_release);
  if (!worker_finished_.load(std::memory_order_acquire)) {
    status_.store(static_cast<int>(StatusCode::kStopped));
  }
}

bool OggVorbisRecorder::Finalize() {
  Stop();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  return worker_result_.load(std::memory_order_acquire);
}

void OggVorbisRecorder::Reset() {
  Stop();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
  first_buffers_.clear();
  tail_buffers_.clear();
  write_counter_.store(0);
  read_counter_.store(0);
  active_input_writers_.store(0);
  worker_finished_.store(true);
  worker_result_.store(false);
  num_processed_buffers_ = 0;
}

OggVorbisRecorder::StatusCode OggVorbisRecorder::status() const {
  return static_cast<StatusCode>(status_.load(std::memory_order_acquire));
}

uint64_t OggVorbisRecorder::dropped_buffer_count() const {
  return dropped_buffer_count_.load(std::memory_order_acquire);
}

bool OggVorbisRecorder::overflowed() const {
  return overflowed_.load(std::memory_order_acquire);
}

void OggVorbisRecorder::CopyInputToRingBuffer(
    const AudioBuffer* input_buffer, AudioBuffer* ring_buffer) const {
  DCHECK(ring_buffer);
  DCHECK_EQ(ring_buffer->num_channels(), num_channels_);
  DCHECK_EQ(ring_buffer->num_frames(), num_frames_);

  ring_buffer->Clear();
  if (input_buffer == nullptr) {
    return;
  }

  DCHECK_EQ(input_buffer->num_frames(), num_frames_);
  if (input_buffer->num_frames() != num_frames_) {
    return;
  }

  const size_t channels = std::min(num_channels_, input_buffer->num_channels());
  for (size_t channel = 0; channel < channels; ++channel) {
    (*ring_buffer)[channel] = (*input_buffer)[channel];
  }
}

void OggVorbisRecorder::WorkerLoop() {
  bool result = true;
  while (true) {
    if (TryPopRingBuffer(&worker_buffer_)) {
      result = ProcessBuffer(worker_buffer_);
      if (!result) {
        break;
      }
      continue;
    }

    const bool input_stopped =
        !accepting_input_.load(std::memory_order_acquire);
    const bool writers_finished =
        active_input_writers_.load(std::memory_order_acquire) == 0;
    if (input_stopped && writers_finished) {
      if (!TryPopRingBuffer(&worker_buffer_)) {
        break;
      }
      result = ProcessBuffer(worker_buffer_);
      if (!result) {
        break;
      }
      continue;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  if (result) {
    result = FinishEncoding();
  } else {
    encoder_.FlushAndClose();
  }

  worker_result_.store(result, std::memory_order_release);
  worker_finished_.store(true, std::memory_order_release);
}

bool OggVorbisRecorder::TryPopRingBuffer(AudioBuffer* output_buffer) {
  const size_t read_counter = read_counter_.load(std::memory_order_relaxed);
  const size_t write_counter = write_counter_.load(std::memory_order_acquire);
  if (read_counter == write_counter) {
    return false;
  }

  *output_buffer = *ring_buffers_[read_counter % ring_buffer_capacity_];
  read_counter_.store(read_counter + 1, std::memory_order_release);
  return true;
}

bool OggVorbisRecorder::ProcessBuffer(const AudioBuffer& input_buffer) {
  ++num_processed_buffers_;
  if (!seamless_ || crossfade_num_buffers_ == 0) {
    return EncodeBuffer(input_buffer);
  }

  if (first_buffers_.size() < crossfade_num_buffers_) {
    first_buffers_.push_back(CloneBuffer(input_buffer));
  }
  tail_buffers_.push_back(CloneBuffer(input_buffer));

  while (tail_buffers_.size() > crossfade_num_buffers_) {
    if (!EncodeBuffer(*tail_buffers_.front())) {
      return false;
    }
    tail_buffers_.pop_front();
  }
  return true;
}

bool OggVorbisRecorder::FinishEncoding() {
  if (num_processed_buffers_ == 0) {
    LOG(WARNING) << "No recorded data";
    status_.store(static_cast<int>(StatusCode::kNoData));
    encoder_.FlushAndClose();
    return false;
  }

  bool saved_without_seamless = false;
  if (seamless_ && crossfade_num_buffers_ > 0) {
    if (num_processed_buffers_ <= crossfade_num_buffers_ ||
        first_buffers_.size() < crossfade_num_buffers_ ||
        tail_buffers_.size() < crossfade_num_buffers_) {
      saved_without_seamless = true;
      LOG(WARNING) << "Recording is shorter than the requested crossfade; "
                      "saving without seamless looping";
      while (!tail_buffers_.empty()) {
        if (!EncodeBuffer(*tail_buffers_.front())) {
          return false;
        }
        tail_buffers_.pop_front();
      }
    } else {
      for (size_t i = 0; i < crossfade_num_buffers_; ++i) {
        const size_t total_crossfade_frames =
            crossfade_num_buffers_ * num_frames_;
        for (size_t channel = 0; channel < num_channels_; ++channel) {
          for (size_t frame = 0; frame < num_frames_; ++frame) {
            const size_t crossfade_frame = i * num_frames_ + frame;
            const float fade_in =
                static_cast<float>(crossfade_frame) /
                static_cast<float>(total_crossfade_frames);
            const float fade_out = 1.0f - fade_in;
            crossfade_buffer_[channel][frame] =
                fade_in * (*first_buffers_[i])[channel][frame] +
                fade_out * (*tail_buffers_[i])[channel][frame];
          }
        }
        if (!EncodeBuffer(crossfade_buffer_)) {
          return false;
        }
      }
      tail_buffers_.clear();
    }
  }

  if (!encoder_.FlushAndClose()) {
    LOG(WARNING) << "Failed to safely close file: " << file_path_;
    status_.store(static_cast<int>(StatusCode::kEncoderError));
    return false;
  }

  status_.store(static_cast<int>(
      saved_without_seamless ? StatusCode::kShortRecordingSavedWithoutSeamless
                             : StatusCode::kFinalized));
  return true;
}

bool OggVorbisRecorder::EncodeBuffer(const AudioBuffer& input_buffer) {
  GetRawChannelDataPointersFromAudioBuffer(input_buffer,
                                           &temp_data_channel_ptrs_);
  if (!encoder_.AddPlanarBuffer(temp_data_channel_ptrs_.data(), num_channels_,
                                num_frames_)) {
    LOG(WARNING) << "Failed to write buffer into file: " << file_path_;
    status_.store(static_cast<int>(StatusCode::kEncoderError));
    return false;
  }
  return true;
}

std::unique_ptr<AudioBuffer> OggVorbisRecorder::CloneBuffer(
    const AudioBuffer& input_buffer) const {
  std::unique_ptr<AudioBuffer> copy(new AudioBuffer(num_channels_, num_frames_));
  *copy = input_buffer;
  return copy;
}

}  // namespace vraudio
