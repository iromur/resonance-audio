#!/bin/bash
# Copyright 2018 Google Inc. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS-IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

# Change working directory to script folder
SCRIPT_DIR="$( cd "$(dirname "$0")" ; pwd -P )"
cd "${SCRIPT_DIR}"

GENERATOR="Ninja"
PROFILE="Release"
VERBOSE_MAKE=""

declare -a BUILD_FLAGS
declare -a CONFIG_FLAGS
declare -a OSX_ARCHITECTURES

ANDROID_NDK="/Applications/Unity/Hub/Editor/2022.3.62f3/PlaybackEngines/AndroidPlayer/NDK"
ANDROID_PLATFORM="android-22"
#ANDROID_ABI="armeabi-v7a with NEON"
ANDROID_ABI="arm64-v8a"

MSVC_GENERATOR="Visual Studio 14 2015 Win64"

function show_help()
{
  cat <<EOF
*** Resonance Audio compilation script ***

Please select a build target:

  -t= | --target=[RESONANCE_AUDIO_API|         # Resonance Audio API C/C++ library
                  RESONANCE_AUDIO_TESTS|       # Resonance Audio unit tests
                  GEOMETRICAL_ACOUSTICS_TESTS| # Geometrical Acoustics unit tests
                  UNITY_PLUGIN|                # Resonance Audio Unity plugin
                  WWISE_AUTHORING_PLUGIN|      # Resonance Audio Wwise authoring plugin
                  WWISE_SOUND_ENGINE_PLUGIN|   # Resonance Audio Wwise sound engine plugin
                  FMOD_PLUGIN|                 # Resonance Audio FMOD plugin
                  VST_MONITOR_PLUGIN]          # Resonance Audio VST monitor plugin

  -p= | --profile=[Debug|Release], default: Release

  -g= | --generator=[Ninja|Unix Makefiles|...], default: Ninja

  -a= | --osx_arch=[x86_64|arm64|x86_64;arm64|...], default: None (native)

  --verbose_make             # Enables verbose make/build output.
  --android_toolchain        # Use Android NDK toolchain (may need adjustments to ANDROID_NDK,
                             # ANDROID_NATIVE_API_LEVEL, ANDROID_ABI script variables).
  --ios_os_toolchain         # Use iOS ARM toolchain.
  --ios_simulator_toolchain  # Use iOS X86 simulator toolchain.
  --msvc_dynamic_runtime     # Enables dynamic runtime environment linking in MSVC builds.
EOF
exit
}

BUILD_TARGET=""

for i in "$@"
do
  case $i in
    -a=*|--osx_arch=*)
      OSX_ARCHITECTURES="${i#*=}"
      shift # past argument=value
      ;;

    -g=*|--generator=*)
      GENERATOR="${i#*=}"
      shift # past argument=value
      ;;

    -p=*|--profile=*)
      PROFILE="${i#*=}"
      shift # past argument=value
      ;;

    -t=*|--target=*)
      BUILD_TARGET="${i#*=}"
      shift # past argument=value
      ;;

    --verbose_make)
      CONFIG_FLAGS+=(-DCMAKE_VERBOSE_MAKEFILE:BOOL=ON)
      shift # past argument with no value
      ;;

    --android_toolchain)
      CONFIG_FLAGS+=(-DCMAKE_TOOLCHAIN_FILE="${ANDROID_NDK}/build/cmake/android.toolchain.cmake")
      CONFIG_FLAGS+=(-DANDROID_PLATFORM="${ANDROID_PLATFORM}")
      CONFIG_FLAGS+=(-DANDROID_ABI="${ANDROID_ABI}")
      shift # past argument with no value
      ;;

    --ios_os_toolchain)
      CONFIG_FLAGS+=(-DCMAKE_TOOLCHAIN_FILE=./third_party/ios-cmake/ios.toolchain.cmake)
      CONFIG_FLAGS+=(-DPLATFORM=OS64)
      shift # past argument with no value
      ;;

    --ios_simulator_toolchain)
      CONFIG_FLAGS+=(-DCMAKE_TOOLCHAIN_FILE=./third_party/ios-cmake/ios.toolchain.cmake)
      CONFIG_FLAGS+=(-DPLATFORM=SIMULATOR64)
      shift # past argument with no value
      ;;

    --msvc_dynamic_runtime)
      CONFIG_FLAGS+=(-DSTATIC_MSVC_RUNTIME:BOOL=OFF)
      shift # past argument with no value
      ;;

    *)
      # unknown option
      echo "Unknown option: ${i}"
      show_help
      ;;
  esac
done

[[ -z "$BUILD_TARGET" ]] && show_help

CONFIG_FLAGS+=(-DCMAKE_BUILD_TYPE=${PROFILE})

# Number of CPU cores/parallel compilation instances (for Darwin/Linux builds)
NUM_CORES=8

# Create build environment.
rm -fr build && mkdir build && cd build

case "$(uname -s)" in
  Darwin)
    if [ ! -z ${OSX_ARCHITECTURES} ]; then
        CONFIG_FLAGS+=(-DCMAKE_OSX_ARCHITECTURES=${OSX_ARCHITECTURES})
    fi
    # BUILD_FLAGS+=(-j "${NUM_CORES}")
    cmake -G"${GENERATOR}"\
      -DBUILD_"${BUILD_TARGET}":BOOL=ON\
      "${CONFIG_FLAGS[@]}" "$@" ..
    ;;

  Linux)
    # BUILD_FLAGS+=(-j "${NUM_CORES}")
    cmake -G"${GENERATOR}"\
      -DBUILD_"${BUILD_TARGET}":BOOL=ON\
      "${CONFIG_FLAGS[@]}" "$@" ..
    ;;

  CYGWIN*|MINGW*|MSYS*)
    cmake -G"${MSVC_GENERATOR}"\
      -DBUILD_"${BUILD_TARGET}":BOOL=ON\
      "${CONFIG_FLAGS[@]}" "$@" ..
    ;;

  *)
    ;;
esac

if echo "${BUILD_TARGET}" | grep -q "TESTS"; then
    cmake --build . --config "${PROFILE}" -- "${BUILD_FLAGS[@]}"
elif [ "${PROFILE}" = "Release" ]; then
    cmake --build . --config "${PROFILE}" --target install/strip -- "${BUILD_FLAGS[@]}"
else
    cmake --build . --config "${PROFILE}" --target install -- "${BUILD_FLAGS[@]}"
fi
