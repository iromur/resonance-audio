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

#ifndef RESONANCE_AUDIO_UTILS_OGG_VORBIS_AUDIO_STREAM_H_
#define RESONANCE_AUDIO_UTILS_OGG_VORBIS_AUDIO_STREAM_H_

#include <memory>
#include <string>

#include "api/resonance_ambisonics_player.h"
#include "vorbis/vorbisfile.h"

namespace vraudio {

// Seekable Ogg/Vorbis AmbiX stream backed by libvorbisfile.
class OggVorbisAudioStream : public AmbisonicAudioStream {
 public:
  static std::unique_ptr<OggVorbisAudioStream> Create(
      const std::string& file_path);

  ~OggVorbisAudioStream() override;

  const AmbisonicAudioStreamInfo& info() const override { return info_; }
  bool Seek(uint64_t frame_index) override;
  size_t ReadPlanar(float* const* output, size_t num_frames) override;

 private:
  OggVorbisAudioStream();

  bool Open(const std::string& file_path);

  OggVorbis_File vorbis_file_;
  AmbisonicAudioStreamInfo info_;
  bool is_open_;
};

}  // namespace vraudio

#endif  // RESONANCE_AUDIO_UTILS_OGG_VORBIS_AUDIO_STREAM_H_
