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
#include <memory>
#include <vector>

#include "base/constants_and_types.h"
#include "third_party/googletest/googletest/include/gtest/gtest.h"

namespace vraudio {

namespace {

const int kSampleRateHz = 48000;
const size_t kNumFramesPerBuffer = 5;
const ResonanceAudioApi::SourceId kTestSourceId = 7;

class FakeAmbisonicAudioStream : public AmbisonicAudioStream {
 public:
  FakeAmbisonicAudioStream(size_t num_channels, size_t num_frames)
      : position_(0), data_(num_channels, std::vector<float>(num_frames)) {
    info_.sample_rate_hz = kSampleRateHz;
    info_.num_channels = num_channels;
    info_.total_frames = num_frames;
    info_.seekable = true;
    for (size_t channel = 0; channel < num_channels; ++channel) {
      for (size_t frame = 0; frame < num_frames; ++frame) {
        data_[channel][frame] =
            static_cast<float>(100 * channel + static_cast<int>(frame));
      }
    }
  }

  const AmbisonicAudioStreamInfo& info() const override { return info_; }

  bool Seek(uint64_t frame_index) override {
    position_ = static_cast<size_t>(
        std::min<uint64_t>(frame_index, info_.total_frames - 1));
    return true;
  }

  size_t ReadPlanar(float* const* output, size_t num_frames) override {
    const size_t frames_to_read = std::min(
        num_frames, static_cast<size_t>(info_.total_frames) - position_);
    for (size_t channel = 0; channel < info_.num_channels; ++channel) {
      std::copy(data_[channel].begin() + position_,
                data_[channel].begin() + position_ + frames_to_read,
                output[channel]);
    }
    position_ += frames_to_read;
    return frames_to_read;
  }

 private:
  AmbisonicAudioStreamInfo info_;
  size_t position_;
  std::vector<std::vector<float>> data_;
};

class FakeResonanceAudioApi : public ResonanceAudioApi {
 public:
  FakeResonanceAudioApi()
      : created_source_channels(0),
        destroyed_source_id(kInvalidSourceId),
        last_source_id(kInvalidSourceId),
        last_volume(1.0f),
        last_rotation{0.0f, 0.0f, 0.0f, 1.0f} {}

  bool FillInterleavedOutputBuffer(size_t num_channels, size_t num_frames,
                                   float* buffer_ptr) override {
    return false;
  }
  bool FillInterleavedOutputBuffer(size_t num_channels, size_t num_frames,
                                   int16* buffer_ptr) override {
    return false;
  }
  bool FillPlanarOutputBuffer(size_t num_channels, size_t num_frames,
                              float* const* buffer_ptr) override {
    return false;
  }
  bool FillPlanarOutputBuffer(size_t num_channels, size_t num_frames,
                              int16* const* buffer_ptr) override {
    return false;
  }
  void SetHeadPosition(float x, float y, float z) override {}
  void SetHeadRotation(float x, float y, float z, float w) override {}
  void SetMasterVolume(float volume) override {}
  void SetStereoSpeakerMode(bool enabled) override {}
  SourceId CreateAmbisonicSource(size_t num_channels) override {
    created_source_channels = num_channels;
    return kTestSourceId;
  }
  SourceId CreateStereoSource(size_t num_channels) override {
    return kInvalidSourceId;
  }
  SourceId CreateSoundObjectSource(RenderingMode rendering_mode) override {
    return kInvalidSourceId;
  }
  void DestroySource(SourceId id) override { destroyed_source_id = id; }
  void SetInterleavedBuffer(SourceId source_id, const float* audio_buffer_ptr,
                            size_t num_channels, size_t num_frames) override {}
  void SetInterleavedBuffer(SourceId source_id, const int16* audio_buffer_ptr,
                            size_t num_channels, size_t num_frames) override {}
  void SetPlanarBuffer(SourceId source_id,
                       const float* const* audio_buffer_ptr,
                       size_t num_channels, size_t num_frames) override {
    last_source_id = source_id;
    last_buffer.assign(num_channels, std::vector<float>(num_frames));
    for (size_t channel = 0; channel < num_channels; ++channel) {
      std::copy(audio_buffer_ptr[channel], audio_buffer_ptr[channel] + num_frames,
                last_buffer[channel].begin());
    }
  }
  void SetPlanarBuffer(SourceId source_id, const int16* const* audio_buffer_ptr,
                       size_t num_channels, size_t num_frames) override {}
  void SetSourceDistanceAttenuation(SourceId source_id,
                                    float distance_attenuation) override {}
  void SetSourceDistanceModel(SourceId source_id, DistanceRolloffModel rolloff,
                              float min_distance,
                              float max_distance) override {}
  void SetSourcePosition(SourceId source_id, float x, float y,
                         float z) override {}
  void SetSourceRoomEffectsGain(SourceId source_id,
                                float room_effects_gain) override {}
  void SetSourceRotation(SourceId source_id, float x, float y, float z,
                         float w) override {
    last_rotation[0] = x;
    last_rotation[1] = y;
    last_rotation[2] = z;
    last_rotation[3] = w;
  }
  void SetSourceVolume(SourceId source_id, float volume) override {
    last_volume = volume;
  }
  void SetSoundObjectDirectivity(SourceId sound_object_source_id, float alpha,
                                 float order) override {}
  void SetSoundObjectListenerDirectivity(SourceId sound_object_source_id,
                                         float alpha, float order) override {}
  void SetSoundObjectNearFieldEffectGain(SourceId sound_object_source_id,
                                         float gain) override {}
  void SetSoundObjectOcclusionIntensity(SourceId sound_object_source_id,
                                        float intensity) override {}
  void SetSoundObjectSpread(SourceId sound_object_source_id,
                            float spread_deg) override {}
  void EnableRoomEffects(bool enable) override {}
  void SetReflectionProperties(
      const ReflectionProperties& reflection_properties) override {}
  void SetReverbProperties(const ReverbProperties& reverb_properties) override {}

  size_t created_source_channels;
  SourceId destroyed_source_id;
  SourceId last_source_id;
  float last_volume;
  float last_rotation[4];
  std::vector<std::vector<float>> last_buffer;
};

std::unique_ptr<FakeAmbisonicAudioStream> CreateFakeStream(
    size_t num_channels = kNumFirstOrderAmbisonicChannels,
    size_t num_frames = 32) {
  return std::unique_ptr<FakeAmbisonicAudioStream>(
      new FakeAmbisonicAudioStream(num_channels, num_frames));
}

}  // namespace

TEST(ResonanceAmbisonicsPlayerTest, RejectsInvalidAmbisonicChannelCount) {
  FakeResonanceAudioApi api;
  ResonanceAmbisonicsPlayer player(&api, kNumFramesPerBuffer, kSampleRateHz);

  EXPECT_FALSE(player.Load(CreateFakeStream(6, 32)));
  EXPECT_EQ(0U, api.created_source_channels);
}

TEST(ResonanceAmbisonicsPlayerTest, ProcessesLoopedPlayback) {
  FakeResonanceAudioApi api;
  ResonanceAmbisonicsPlayer player(&api, kNumFramesPerBuffer, kSampleRateHz);
  ASSERT_TRUE(player.Load(CreateFakeStream()));
  player.SetStartTime(2.0f / static_cast<float>(kSampleRateHz));
  player.SetEndTime(5.0f / static_cast<float>(kSampleRateHz));
  player.SetLoop(true);
  player.Play();

  player.Process(kNumFramesPerBuffer);

  ASSERT_EQ(kNumFirstOrderAmbisonicChannels, api.last_buffer.size());
  const float expected[kNumFramesPerBuffer] = {2.0f, 3.0f, 4.0f, 2.0f, 3.0f};
  for (size_t frame = 0; frame < kNumFramesPerBuffer; ++frame) {
    EXPECT_FLOAT_EQ(expected[frame], api.last_buffer[0][frame]);
  }
}

TEST(ResonanceAmbisonicsPlayerTest, UsesHermiteInterpolationForPlaybackSpeed) {
  FakeResonanceAudioApi api;
  ResonanceAmbisonicsPlayer player(&api, kNumFramesPerBuffer, kSampleRateHz);
  ASSERT_TRUE(player.Load(CreateFakeStream()));
  player.SetStartTime(3.0f / static_cast<float>(kSampleRateHz));
  player.SetEndTime(11.0f / static_cast<float>(kSampleRateHz));
  player.SetPlaybackSpeed(0.5f);
  player.Play();

  player.Process(2);
  player.Process(4);

  ASSERT_EQ(kNumFirstOrderAmbisonicChannels, api.last_buffer.size());
  const float expected[4] = {4.0f, 4.5f, 5.0f, 5.5f};
  for (size_t frame = 0; frame < 4; ++frame) {
    EXPECT_NEAR(expected[frame], api.last_buffer[0][frame], 1e-5f);
  }
}

TEST(ResonanceAmbisonicsPlayerTest, ForwardsVolumeAndRotation) {
  FakeResonanceAudioApi api;
  ResonanceAmbisonicsPlayer player(&api, kNumFramesPerBuffer, kSampleRateHz);
  ASSERT_TRUE(player.Load(CreateFakeStream()));
  player.SetVolume(0.25f);
  player.SetRotation(0.1f, 0.2f, 0.3f, 0.9f);
  player.Play();

  player.Process(kNumFramesPerBuffer);

  EXPECT_FLOAT_EQ(0.25f, api.last_volume);
  EXPECT_FLOAT_EQ(0.1f, api.last_rotation[0]);
  EXPECT_FLOAT_EQ(0.2f, api.last_rotation[1]);
  EXPECT_FLOAT_EQ(0.3f, api.last_rotation[2]);
  EXPECT_FLOAT_EQ(0.9f, api.last_rotation[3]);
}

}  // namespace vraudio
