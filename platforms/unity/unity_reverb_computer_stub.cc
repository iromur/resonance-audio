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

#include "platforms/unity/unity_reverb_computer.h"

#include <algorithm>

#include "base/constants_and_types.h"
#include "base/logging.h"

namespace vraudio {
namespace unity {

void InitializeReverbComputer(int num_vertices, int num_triangles,
                              float* vertices, int* triangles,
                              int* material_indices,
                              float scattering_coefficient) {
  LOG(WARNING)
      << "Unity reverb baking is disabled in this build. "
      << "Skipping scene initialization for " << num_vertices
      << " vertices and " << num_triangles << " triangles.";
}

bool ComputeRt60sAndProxyRoom(int total_num_paths, int num_paths_per_batch,
                              int max_depth, float energy_threshold,
                              float sample_position[3],
                              float listener_sphere_radius, float sampling_rate,
                              int impulse_response_num_samples,
                              float* output_rt60s,
                              RoomProperties* output_proxy_room) {
  LOG(ERROR)
      << "Unity reverb baking is unavailable in this build because Embree "
      << "support is temporarily disabled.";

  if (output_rt60s != nullptr) {
    std::fill(output_rt60s, output_rt60s + kNumReverbOctaveBands, 0.0f);
  }
  if (output_proxy_room != nullptr) {
    *output_proxy_room = RoomProperties();
  }

  return false;
}

}  // namespace unity
}  // namespace vraudio
