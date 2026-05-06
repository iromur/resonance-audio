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

#include "platforms/unity/unity.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <mutex>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "api/resonance_ambisonics_player.h"
#include "base/audio_buffer.h"
#include "base/constants_and_types.h"
#include "base/logging.h"
#include "base/misc_math.h"
#include "graph/resonance_audio_api_impl.h"
#include "platforms/common/room_effects_utils.h"
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
#include "utils/ogg_vorbis_audio_stream.h"
#include "utils/ogg_vorbis_recorder.h"
#endif

namespace vraudio {
namespace unity {

namespace {

// Output channels must be stereo for the ResonanceAudio system to run properly.
constexpr size_t kNumOutputChannels = 2;

#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
// Ambisonics order (index) to recording channels.
constexpr std::array<size_t, 4> kNumRecordingChannelsByAmbisonicsOrder {
  kNumMonoChannels,
  kNumFirstOrderAmbisonicChannels,
  kNumSecondOrderAmbisonicChannels,
  kNumThirdOrderAmbisonicChannels
};

// Ring buffer duration hard limit. This keeps streaming memory bounded even if
// Unity passes a large serialized value.
constexpr float kMaxRingBufferDurationSeconds = 10.0f;

// Seamless crossfade duration hard limit.
constexpr float kMaxCrossfadeDurationSeconds = 10.0f;

// Record compression quality.
constexpr float kRecordQuality = 1.0f;

size_t SecondsToBufferCount(float seconds, int sample_rate,
                            size_t frames_per_buffer) {
  if (seconds <= 0.0f || sample_rate <= 0 || frames_per_buffer == 0) {
    return 0;
  }
  return static_cast<size_t>(
      std::ceil((seconds * static_cast<float>(sample_rate)) /
                static_cast<float>(frames_per_buffer)));
}
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)

// Stores the necessary components for the ResonanceAudio system. Methods called
// from the native implementation below must check the validity of this
// instance.
struct ResonanceAudioSystem {
  ResonanceAudioSystem(int sample_rate, size_t num_channels,
                       size_t frames_per_buffer)
      : api(CreateResonanceAudioApi(num_channels, frames_per_buffer,
                                    sample_rate))
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
        , sample_rate(sample_rate),
        frames_per_buffer(frames_per_buffer),
        is_recording_soundfield(false),
        num_record_channels(0)
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  {}

  // ResonanceAudio API instance to communicate with the internal system.
  std::unique_ptr<ResonanceAudioApi> api;

  // AmbiX file players that feed ambisonic source buffers into |api|.
  std::mutex ambisonics_players_mutex;
  std::unordered_map<int, std::shared_ptr<ResonanceAmbisonicsPlayer>>
      ambisonics_players;
  std::atomic<int> next_ambisonics_player_id{1};

  // Default room properties, which effectively disable the room effects.
  ReflectionProperties null_reflection_properties;
  ReverbProperties null_reverb_properties;

#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  // Constants we need later but cannot access from ResonanceAudioApi.
  const int sample_rate;
  const size_t frames_per_buffer;

  // Denotes whether the soundfield recording is currently in progress.
  std::atomic<bool> is_recording_soundfield;

  // Last initialized number of recording channels.
  size_t num_record_channels;

  // Ambisonic soundfield recorder.
  std::unique_ptr<OggVorbisRecorder> soundfield_recorder;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
};

// Singleton |ResonanceAudioSystem| instance to communicate with the internal
// API.
static std::shared_ptr<ResonanceAudioSystem> resonance_audio = nullptr;

std::shared_ptr<ResonanceAmbisonicsPlayer> GetAmbisonicsPlayer(
    int player_id) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return nullptr;
  }
  std::lock_guard<std::mutex> lock(
      resonance_audio_copy->ambisonics_players_mutex);
  const auto player_itr =
      resonance_audio_copy->ambisonics_players.find(player_id);
  if (player_itr == resonance_audio_copy->ambisonics_players.end()) {
    return nullptr;
  }
  return player_itr->second;
}

}  // namespace

void Initialize(int sample_rate, size_t num_channels,
                size_t frames_per_buffer) {
  CHECK_GE(sample_rate, 0);
  CHECK_EQ(num_channels, kNumOutputChannels);
  CHECK_GE(frames_per_buffer, 0);
  resonance_audio = std::make_shared<ResonanceAudioSystem>(
      sample_rate, num_channels, frames_per_buffer);
}

void Shutdown() { resonance_audio.reset(); }

void ProcessListener(size_t num_frames, float* output) {
  CHECK(output != nullptr);

  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return;
  }

  std::vector<std::shared_ptr<ResonanceAmbisonicsPlayer>> ambisonics_players;
  {
    std::lock_guard<std::mutex> lock(
        resonance_audio_copy->ambisonics_players_mutex);
    ambisonics_players.reserve(
        resonance_audio_copy->ambisonics_players.size());
    for (const auto& player : resonance_audio_copy->ambisonics_players) {
      ambisonics_players.push_back(player.second);
    }
  }
  for (const auto& player : ambisonics_players) {
    player->Process(num_frames);
  }

  if (!resonance_audio_copy->api->FillInterleavedOutputBuffer(
          kNumOutputChannels, num_frames, output)) {
    // No valid output was rendered, fill the output buffer with zeros.
    const size_t buffer_size_samples = kNumOutputChannels * num_frames;
    CHECK(!vraudio::DoesIntegerMultiplicationOverflow<size_t>(
        kNumOutputChannels, num_frames, buffer_size_samples));

    std::fill(output, output + buffer_size_samples, 0.0f);
  }

#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  if (resonance_audio_copy->is_recording_soundfield.load()) {
    if (resonance_audio_copy->soundfield_recorder == nullptr) {
      return;
    }

    auto* const resonance_audio_api_impl =
        static_cast<ResonanceAudioApiImpl*>(resonance_audio_copy->api.get());
    const auto* soundfield_buffer =
        resonance_audio_api_impl->GetAmbisonicOutputBuffer();
    resonance_audio_copy->soundfield_recorder->AddInput(soundfield_buffer);
  }
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

void SetListenerGain(float gain) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetMasterVolume(gain);
  }
}

void SetListenerStereoSpeakerMode(bool enable_stereo_speaker_mode) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetStereoSpeakerMode(enable_stereo_speaker_mode);
  }
}

void SetListenerTransform(float px, float py, float pz, float qx, float qy,
                          float qz, float qw) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetHeadPosition(px, py, pz);
    resonance_audio_copy->api->SetHeadRotation(qx, qy, qz, qw);
  }
}

ResonanceAudioApi::SourceId CreateSoundfield(int num_channels) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    return resonance_audio_copy->api->CreateAmbisonicSource(num_channels);
  }
  return ResonanceAudioApi::kInvalidSourceId;
}

ResonanceAudioApi::SourceId CreateSoundObject(RenderingMode rendering_mode) {
  SourceId id = ResonanceAudioApi::kInvalidSourceId;
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    id = resonance_audio_copy->api->CreateSoundObjectSource(rendering_mode);
    resonance_audio_copy->api->SetSourceDistanceModel(
        id, DistanceRolloffModel::kNone, 0.0f, 0.0f);
  }
  return id;
}

void DestroySource(ResonanceAudioApi::SourceId id) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->DestroySource(id);
  }
}

void ProcessSource(ResonanceAudioApi::SourceId id, size_t num_channels,
                   size_t num_frames, float* input) {
  CHECK(input != nullptr);

  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetInterleavedBuffer(id, input, num_channels,
                                                    num_frames);
  }
}

void SetSourceDirectivity(ResonanceAudioApi::SourceId id, float alpha,
                          float order) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSoundObjectDirectivity(id, alpha, order);
  }
}

void SetSourceDistanceAttenuation(ResonanceAudioApi::SourceId id,
                                  float distance_attenuation) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSourceDistanceAttenuation(
        id, distance_attenuation);
  }
}

void SetSourceGain(ResonanceAudioApi::SourceId id, float gain) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSourceVolume(id, gain);
  }
}

void SetSourceListenerDirectivity(ResonanceAudioApi::SourceId id, float alpha,
                                  float order) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSoundObjectListenerDirectivity(id, alpha,
                                                                 order);
  }
}

void SetSourceNearFieldEffectGain(ResonanceAudioApi::SourceId id,
                                  float near_field_effect_gain) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSoundObjectNearFieldEffectGain(
        id, near_field_effect_gain);
  }
}

void SetSourceOcclusionIntensity(ResonanceAudioApi::SourceId id,
                                 float intensity) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSoundObjectOcclusionIntensity(id, intensity);
  }
}

void SetSourceRoomEffectsGain(ResonanceAudioApi::SourceId id,
                              float room_effects_gain) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSourceRoomEffectsGain(id, room_effects_gain);
  }
}

void SetSourceSpread(int id, float spread_deg) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSoundObjectSpread(id, spread_deg);
  }
}

void SetSourceTransform(int id, float px, float py, float pz, float qx,
                        float qy, float qz, float qw) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy != nullptr) {
    resonance_audio_copy->api->SetSourcePosition(id, px, py, pz);
    resonance_audio_copy->api->SetSourceRotation(id, qx, qy, qz, qw);
  }
}

void SetRoomProperties(RoomProperties* room_properties, float* rt60s) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return;
  }
  if (room_properties == nullptr) {
    resonance_audio_copy->api->SetReflectionProperties(
        resonance_audio_copy->null_reflection_properties);
    resonance_audio_copy->api->SetReverbProperties(
        resonance_audio_copy->null_reverb_properties);
    return;
  }

  const auto reflection_properties =
      ComputeReflectionProperties(*room_properties);
  resonance_audio_copy->api->SetReflectionProperties(reflection_properties);
  const auto reverb_properties =
      (rt60s == nullptr)
          ? ComputeReverbProperties(*room_properties)
          : ComputeReverbPropertiesFromRT60s(
                rt60s, room_properties->reverb_brightness,
                room_properties->reverb_time, room_properties->reverb_gain);
  resonance_audio_copy->api->SetReverbProperties(reverb_properties);
}

int CreateResonanceAmbisonicsPlayer(const char* file_path) {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr || file_path == nullptr ||
      file_path[0] == '\0') {
    return ResonanceAudioApi::kInvalidSourceId;
  }

  std::unique_ptr<OggVorbisAudioStream> stream =
      OggVorbisAudioStream::Create(file_path);
  if (stream == nullptr) {
    return ResonanceAudioApi::kInvalidSourceId;
  }

  std::shared_ptr<ResonanceAmbisonicsPlayer> player(
      new ResonanceAmbisonicsPlayer(resonance_audio_copy->api.get(),
                                    resonance_audio_copy->frames_per_buffer,
                                    resonance_audio_copy->sample_rate));
  if (!player->Load(std::move(stream))) {
    return ResonanceAudioApi::kInvalidSourceId;
  }

  const int player_id =
      resonance_audio_copy->next_ambisonics_player_id.fetch_add(1);
  {
    std::lock_guard<std::mutex> lock(
        resonance_audio_copy->ambisonics_players_mutex);
    resonance_audio_copy->ambisonics_players[player_id] = player;
  }
  return player_id;
#else
  static_cast<void>(file_path);
  LOG(ERROR) << "Ambisonics player support requires Ogg/Vorbis support.";
  return ResonanceAudioApi::kInvalidSourceId;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

void DestroyResonanceAmbisonicsPlayer(int player_id) {
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(
      resonance_audio_copy->ambisonics_players_mutex);
  resonance_audio_copy->ambisonics_players.erase(player_id);
}

void ResonanceAmbisonicsPlayerPlay(int player_id) {
  auto player = GetAmbisonicsPlayer(player_id);
  if (player != nullptr) {
    player->Play();
  }
}

void ResonanceAmbisonicsPlayerStop(int player_id) {
  auto player = GetAmbisonicsPlayer(player_id);
  if (player != nullptr) {
    player->Stop();
  }
}

void ResonanceAmbisonicsPlayerRewind(int player_id) {
  auto player = GetAmbisonicsPlayer(player_id);
  if (player != nullptr) {
    player->Rewind();
  }
}

void ResonanceAmbisonicsPlayerSetPlayback(
    int player_id, float start_time_seconds, float end_time_seconds,
    float playback_speed, bool loop, float volume) {
  auto player = GetAmbisonicsPlayer(player_id);
  if (player != nullptr) {
    player->SetStartTime(start_time_seconds);
    player->SetEndTime(end_time_seconds);
    player->SetPlaybackSpeed(playback_speed);
    player->SetLoop(loop);
    player->SetVolume(volume);
  }
}

void ResonanceAmbisonicsPlayerSetRotation(int player_id, float qx, float qy,
                                          float qz, float qw) {
  auto player = GetAmbisonicsPlayer(player_id);
  if (player != nullptr) {
    player->SetRotation(qx, qy, qz, qw);
  }
}

float ResonanceAmbisonicsPlayerGetDuration(int player_id) {
  auto player = GetAmbisonicsPlayer(player_id);
  return player == nullptr ? 0.0f : player->duration();
}

int ResonanceAmbisonicsPlayerGetChannelCount(int player_id) {
  auto player = GetAmbisonicsPlayer(player_id);
  return player == nullptr ? 0 : static_cast<int>(player->num_channels());
}

int ResonanceAmbisonicsPlayerGetSampleRate(int player_id) {
  auto player = GetAmbisonicsPlayer(player_id);
  return player == nullptr ? 0 : player->sample_rate_hz();
}

bool InitSoundfieldRecorder(const char* file_path, size_t ambisonics_order,
                            bool seamless,
                            float ring_buffer_duration_seconds,
                            float crossfade_duration_seconds) {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return false;
  }
  if (resonance_audio_copy->is_recording_soundfield.load()) {
    LOG(ERROR)
        << "Cannot initialize soundfield recorder while recording is in "
           "progress";
    return false;
  }

  if (file_path == nullptr || file_path[0] == '\0') {
    LOG(ERROR) << "Cannot initialize soundfield recorder without a file path";
    return false;
  }

  // Determine number of recording channels.
  ambisonics_order = std::min(ambisonics_order,
                              kNumRecordingChannelsByAmbisonicsOrder.size() - 1);
  const auto num_record_channels =
      kNumRecordingChannelsByAmbisonicsOrder.at(ambisonics_order);

  resonance_audio_copy->num_record_channels = num_record_channels;
  const auto frames_per_buffer = resonance_audio_copy->frames_per_buffer;
  const auto sample_rate = resonance_audio_copy->sample_rate;
  const float clamped_ring_duration = std::min(
      ring_buffer_duration_seconds, kMaxRingBufferDurationSeconds);
  const size_t requested_ring_buffer_count =
      SecondsToBufferCount(clamped_ring_duration, sample_rate,
                           frames_per_buffer);
  if (requested_ring_buffer_count == 0) {
    LOG(ERROR) << "Cannot initialize soundfield recorder with zero ring "
                  "buffer duration";
    return false;
  }
  const size_t ring_buffer_capacity =
      std::max<size_t>(2, requested_ring_buffer_count);

  const float clamped_crossfade_duration =
      std::min(crossfade_duration_seconds, kMaxCrossfadeDurationSeconds);
  const size_t crossfade_num_buffers =
      (seamless && clamped_crossfade_duration > 0.0f)
          ? std::max<size_t>(
                1, SecondsToBufferCount(clamped_crossfade_duration,
                                        sample_rate, frames_per_buffer))
          : 0;

  // Create soundfield recorder object.
  resonance_audio_copy->soundfield_recorder.reset(
      new OggVorbisRecorder(sample_rate, num_record_channels,
                            frames_per_buffer, ring_buffer_capacity,
                            std::string(file_path), seamless,
                            crossfade_num_buffers));

  return true;
#else
  static_cast<void>(file_path);
  static_cast<void>(ambisonics_order);
  static_cast<void>(seamless);
  static_cast<void>(ring_buffer_duration_seconds);
  static_cast<void>(crossfade_duration_seconds);
  LOG(ERROR) << "Soundfield recording support is not enabled in this build.";
  return false;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

bool StartSoundfieldRecorder() {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return false;
  }

  if (resonance_audio_copy->soundfield_recorder == nullptr) {
    LOG(ERROR) << "Soundfield recorder object not initialized, call "
                  "InitSoundfieldRecorder() first";
    return false;
  }

  if (resonance_audio_copy->is_recording_soundfield.load()) {
    LOG(ERROR) << "Another soundfield recording already in progress";
    return false;
  }

  if (!resonance_audio_copy->soundfield_recorder->Start(kRecordQuality)) {
    return false;
  }
  resonance_audio_copy->is_recording_soundfield.store(true);
  return true;
#else
  LOG(ERROR) << "Soundfield recording support is not enabled in this build.";
  return false;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

bool StopSoundfieldRecorder() {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return false;
  }

  if (!resonance_audio_copy->is_recording_soundfield.exchange(false)) {
    LOG(ERROR) << "No recorded soundfield found";
    return false;
  }

  if (resonance_audio_copy->soundfield_recorder != nullptr) {
    resonance_audio_copy->soundfield_recorder->Stop();
  }
  return true;
#else
  LOG(ERROR) << "Soundfield recording support is not enabled in this build.";
  return false;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

bool WriteSoundfieldRecordingToFile() {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr) {
    return false;
  }

  if (resonance_audio_copy->soundfield_recorder == nullptr) {
    LOG(ERROR) << "Soundfield recorder object not initialized, call "
                  "InitSoundfieldRecorder() first";
    return false;
  }

  // Stop recording just in case.
  resonance_audio_copy->is_recording_soundfield.store(false);
  return resonance_audio_copy->soundfield_recorder->Finalize();
#else
  LOG(ERROR) << "Soundfield recording support is not enabled in this build.";
  return false;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

int GetSoundfieldRecorderStatus() {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr ||
      resonance_audio_copy->soundfield_recorder == nullptr) {
    return static_cast<int>(OggVorbisRecorder::StatusCode::kInvalidState);
  }
  return static_cast<int>(resonance_audio_copy->soundfield_recorder->status());
#else
  LOG(ERROR) << "Soundfield recording support is not enabled in this build.";
  return 9;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

uint64_t GetSoundfieldRecorderDroppedBufferCount() {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr ||
      resonance_audio_copy->soundfield_recorder == nullptr) {
    return 0;
  }
  return resonance_audio_copy->soundfield_recorder->dropped_buffer_count();
#else
  LOG(ERROR) << "Soundfield recording support is not enabled in this build.";
  return 0;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

bool GetSoundfieldRecorderOverflowed() {
#if defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
  auto resonance_audio_copy = resonance_audio;
  if (resonance_audio_copy == nullptr ||
      resonance_audio_copy->soundfield_recorder == nullptr) {
    return false;
  }
  return resonance_audio_copy->soundfield_recorder->overflowed();
#else
  LOG(ERROR) << "Soundfield recording support is not enabled in this build.";
  return false;
#endif  // defined(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
}

}  // namespace unity
}  // namespace vraudio
