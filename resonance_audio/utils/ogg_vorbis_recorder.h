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

#ifndef RESONANCE_AUDIO_UTILS_OGG_VORBIS_RECORDER_H_
#define RESONANCE_AUDIO_UTILS_OGG_VORBIS_RECORDER_H_

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "base/audio_buffer.h"
#include "utils/buffer_crossfader.h"
#include "utils/vorbis_stream_encoder.h"

namespace vraudio {

// Class that takes audio buffers as input and writes them into a compressed OGG
// Vorbis file.

class OggVorbisRecorder {
 public:
  enum class StatusCode {
    kOk = 0,
    kRecording = 1,
    kStopped = 2,
    kFinalized = 3,
    kOverflow = 4,
    kFileOpenFailed = 5,
    kEncoderError = 6,
    kNoData = 7,
    kShortRecordingSavedWithoutSeamless = 8,
    kInvalidState = 9,
  };

  // Constructs a new recorder with given sampling rate and number of channels,
  // writing directly to |file_path| once started.
  OggVorbisRecorder(int sample_rate_hz, size_t num_channels, size_t num_frames,
                    size_t ring_buffer_capacity,
                    const std::string& file_path, bool seamless,
                    size_t crossfade_num_buffers);

  ~OggVorbisRecorder();

  // Initializes the encoder and starts the worker thread.
  //
  // @param quality Compression quality of the record. The usable range is from
  //     -0.1 (lowest quality, smallest file) to 1.0 (highest quality, largest
  //     file).
  // @return False if the encoder cannot initialize or the recorder is already
  //     active.
  bool Start(float quality);

  // Adds next input buffer to the recording ring. This method is intended to be
  // called from the audio thread. If the worker thread falls behind, the buffer
  // is dropped and |dropped_buffer_count| is incremented.
  //
  // @param input_buffer Next audio buffer to be recorded.
  void AddInput(const AudioBuffer* input_buffer);

  // Stops accepting input buffers.
  void Stop();

  // Finalizes the stream and closes the output file.
  //
  // @return False if the worker thread encountered an encoder or file error.
  bool Finalize();

  // Stops any active worker and clears in-memory state.
  void Reset();

  // Returns the current recorder status.
  StatusCode status() const;

  // Returns the total number of buffers dropped due to ring overflow.
  uint64_t dropped_buffer_count() const;

  // Returns whether the input ring has overflowed since the last Start().
  bool overflowed() const;

 private:
  // Copies one input buffer into a preallocated ring slot.
  void CopyInputToRingBuffer(const AudioBuffer* input_buffer,
                             AudioBuffer* ring_buffer) const;

  // Worker thread entry point.
  void WorkerLoop();

  // Copies the next available ring buffer into |output_buffer|.
  bool TryPopRingBuffer(AudioBuffer* output_buffer);

  // Processes a copied input buffer on the worker thread.
  bool ProcessBuffer(const AudioBuffer& input_buffer);

  // Completes the seamless tail, flushes the encoder, and updates status.
  bool FinishEncoding();

  // Encodes a single buffer into the Vorbis stream.
  bool EncodeBuffer(const AudioBuffer& input_buffer);

  // Makes a heap-owned copy of |input_buffer| for the seamless caches.
  std::unique_ptr<AudioBuffer> CloneBuffer(
      const AudioBuffer& input_buffer) const;

  // Record sampling rate.
  const int sample_rate_hz_;

  // Record number of channels.
  const size_t num_channels_;

  // Record number of frames per buffer.
  const size_t num_frames_;

  // Maximum number of buffers that can be queued between the audio thread and
  // worker thread.
  const size_t ring_buffer_capacity_;

  // Final output path opened by Start().
  const std::string file_path_;

  // True if the final buffers should be crossfaded with the first buffers.
  const bool seamless_;

  // Number of full audio buffers to keep for the seamless crossfade.
  const size_t crossfade_num_buffers_;

  // Preallocated single-producer/single-consumer ring buffers.
  std::vector<std::unique_ptr<AudioBuffer>> ring_buffers_;

  // Monotonic ring counters used by the audio thread and worker thread.
  std::atomic<size_t> write_counter_;
  std::atomic<size_t> read_counter_;

  // Number of AddInput calls currently copying into the ring.
  std::atomic<size_t> active_input_writers_;

  // True while AddInput should accept buffers.
  std::atomic<bool> accepting_input_;

  // True once the worker has completed.
  std::atomic<bool> worker_finished_;

  // Worker result returned by Finalize().
  std::atomic<bool> worker_result_;

  // Current status exposed to Unity.
  std::atomic<int> status_;

  // Ring overflow status exposed to Unity.
  std::atomic<uint64_t> dropped_buffer_count_;
  std::atomic<bool> overflowed_;

  // Worker thread that performs Vorbis encoding.
  std::thread worker_thread_;

  // Temporary vector to extract pointers to planar channels in an
  // |AudioBuffer|.
  std::vector<const float*> temp_data_channel_ptrs_;

  // Worker-owned copy of the current ring buffer.
  AudioBuffer worker_buffer_;

  // First buffers cached for seamless loop finalization.
  std::deque<std::unique_ptr<AudioBuffer>> first_buffers_;

  // Tail buffers that have not yet been encoded because they may need the
  // seamless end crossfade.
  std::deque<std::unique_ptr<AudioBuffer>> tail_buffers_;

  // Number of input buffers processed by the worker.
  uint64_t num_processed_buffers_;

  // Buffer crossfader that is used to create seamless loop.
  BufferCrossfader crossfader_;

  // Temporary buffer to store the crossfaded output.
  AudioBuffer crossfade_buffer_;

  // OGG Vorbis encoder to write record data into file in compressed format.
  VorbisStreamEncoder encoder_;
};

}  // namespace vraudio

#endif  // RESONANCE_AUDIO_UTILS_OGG_VORBIS_RECORDER_H_
