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

#ifndef RESONANCE_AUDIO_API_RESONANCE_AMBISONICS_PLAYER_H_
#define RESONANCE_AUDIO_API_RESONANCE_AMBISONICS_PLAYER_H_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "api/resonance_audio_api.h"

namespace vraudio {

struct AmbisonicAudioStreamInfo {
  AmbisonicAudioStreamInfo()
      : sample_rate_hz(0),
        num_channels(0),
        total_frames(0),
        seekable(false) {}

  int sample_rate_hz;
  size_t num_channels;
  uint64_t total_frames;
  bool seekable;
};

// Interface for decoder or engine-backed AmbiX streams consumed by
// |ResonanceAmbisonicsPlayer|. Implementations provide planar float PCM in
// AmbiX channel order (ACN, SN3D).
class AmbisonicAudioStream {
 public:
  virtual ~AmbisonicAudioStream() {}

  virtual const AmbisonicAudioStreamInfo& info() const = 0;
  virtual bool Seek(uint64_t frame_index) = 0;
  virtual size_t ReadPlanar(float* const* output, size_t num_frames) = 0;
};

// Engine-neutral AmbiX playback helper. Frontends own lifecycle and call
// |Process| once per render buffer before the corresponding
// |ResonanceAudioApi::Fill*OutputBuffer| call.
class ResonanceAmbisonicsPlayer {
 public:
  ResonanceAmbisonicsPlayer(ResonanceAudioApi* resonance_audio_api,
                            size_t frames_per_buffer,
                            int output_sample_rate_hz);
  ~ResonanceAmbisonicsPlayer();

  bool Load(std::unique_ptr<AmbisonicAudioStream> stream);

  void Play();
  void Stop();
  void Rewind();
  void Process(size_t num_frames);

  void SetStartTime(float start_time_seconds);
  void SetEndTime(float end_time_seconds);
  void SetPlaybackSpeed(float playback_speed);
  void SetLoop(bool loop);
  void SetVolume(float volume);
  void SetRotation(float x, float y, float z, float w);

  bool is_loaded() const { return stream_ != nullptr; }
  bool is_playing() const { return is_playing_.load(); }
  float duration() const;
  int sample_rate_hz() const;
  size_t num_channels() const;

 private:
  void ResetSource();
  void ResetPlaybackPosition(double frame_position);
  void EnsureOutputBuffers(size_t num_frames);
  bool RenderNextBuffer(size_t num_frames);
  float GetInterpolatedSample(size_t channel, double frame_position);
  float GetSample(size_t channel, int64_t frame_index);
  bool EnsureFrameCached(uint64_t frame_index);
  bool ReadMoreFrames();
  void SeekStream(uint64_t frame_index);
  uint64_t ResolveFrameIndex(int64_t frame_index) const;
  void DropCachedFramesBefore(uint64_t frame_index);
  uint64_t GetStartFrame() const;
  uint64_t GetEndFrame() const;
  double SmoothPlaybackSpeed(float target_speed);

  ResonanceAudioApi* const resonance_audio_api_;
  const size_t frames_per_buffer_;
  const int output_sample_rate_hz_;

  std::unique_ptr<AmbisonicAudioStream> stream_;
  AmbisonicAudioStreamInfo stream_info_;
  ResonanceAudioApi::SourceId source_id_;

  std::atomic<bool> is_playing_;
  std::atomic<bool> rewind_requested_;
  std::atomic<float> start_time_seconds_;
  std::atomic<float> end_time_seconds_;
  std::atomic<float> playback_speed_;
  std::atomic<bool> loop_;
  std::atomic<float> volume_;
  std::atomic<float> rotation_x_;
  std::atomic<float> rotation_y_;
  std::atomic<float> rotation_z_;
  std::atomic<float> rotation_w_;

  double frame_position_;
  double smoothed_playback_speed_;
  bool speed_smoothing_initialized_;

  uint64_t cache_start_frame_;
  uint64_t stream_next_frame_;
  std::vector<std::vector<float>> cached_frames_;
  std::vector<std::vector<float>> read_buffer_;
  std::vector<float*> read_buffer_ptrs_;
  std::vector<std::vector<float>> output_buffer_;
  std::vector<const float*> output_buffer_ptrs_;
};

}  // namespace vraudio

#endif  // RESONANCE_AUDIO_API_RESONANCE_AMBISONICS_PLAYER_H_
