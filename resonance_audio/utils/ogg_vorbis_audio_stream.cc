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

#include "utils/ogg_vorbis_audio_stream.h"

#include <algorithm>

#include "base/logging.h"

namespace vraudio {

std::unique_ptr<OggVorbisAudioStream> OggVorbisAudioStream::Create(
    const std::string& file_path) {
  std::unique_ptr<OggVorbisAudioStream> stream(new OggVorbisAudioStream());
  if (!stream->Open(file_path)) {
    return std::unique_ptr<OggVorbisAudioStream>();
  }
  return stream;
}

OggVorbisAudioStream::OggVorbisAudioStream() : is_open_(false) {}

OggVorbisAudioStream::~OggVorbisAudioStream() {
  if (is_open_) {
    ov_clear(&vorbis_file_);
  }
}

bool OggVorbisAudioStream::Open(const std::string& file_path) {
  if (is_open_) {
    ov_clear(&vorbis_file_);
    is_open_ = false;
  }

  if (ov_fopen(file_path.c_str(), &vorbis_file_) != 0) {
    LOG(ERROR) << "Could not open Ogg/Vorbis file: " << file_path;
    return false;
  }
  is_open_ = true;

  vorbis_info* vorbis_info = ov_info(&vorbis_file_, -1);
  if (vorbis_info == nullptr) {
    LOG(ERROR) << "Could not read Ogg/Vorbis stream info: " << file_path;
    return false;
  }

  const ogg_int64_t total_pcm_frames = ov_pcm_total(&vorbis_file_, -1);
  info_.sample_rate_hz = static_cast<int>(vorbis_info->rate);
  info_.num_channels = static_cast<size_t>(vorbis_info->channels);
  info_.total_frames =
      total_pcm_frames > 0 ? static_cast<uint64_t>(total_pcm_frames) : 0;
  info_.seekable = ov_seekable(&vorbis_file_) != 0;

  if (!info_.seekable || info_.total_frames == 0) {
    LOG(ERROR) << "Ogg/Vorbis AmbiX playback requires a seekable file: "
               << file_path;
    return false;
  }

  return Seek(0);
}

bool OggVorbisAudioStream::Seek(uint64_t frame_index) {
  if (!is_open_) {
    return false;
  }
  const uint64_t clamped_frame = std::min(frame_index, info_.total_frames - 1);
  return ov_pcm_seek(&vorbis_file_,
                     static_cast<ogg_int64_t>(clamped_frame)) == 0;
}

size_t OggVorbisAudioStream::ReadPlanar(float* const* output,
                                        size_t num_frames) {
  if (!is_open_ || output == nullptr || num_frames == 0) {
    return 0;
  }

  size_t frames_read = 0;
  while (frames_read < num_frames) {
    float** vorbis_pcm = nullptr;
    int bitstream = 0;
    const long requested_frames =
        static_cast<long>(num_frames - frames_read);
    const long result =
        ov_read_float(&vorbis_file_, &vorbis_pcm, requested_frames, &bitstream);
    if (result == 0) {
      break;
    }
    if (result < 0) {
      continue;
    }

    const size_t decoded_frames = static_cast<size_t>(result);
    for (size_t channel = 0; channel < info_.num_channels; ++channel) {
      std::copy(vorbis_pcm[channel], vorbis_pcm[channel] + decoded_frames,
                output[channel] + frames_read);
    }
    frames_read += decoded_frames;
  }
  return frames_read;
}

}  // namespace vraudio
