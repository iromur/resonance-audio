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

if (WIN32)
    set(STATIC_LIB_EXT ".lib")
    if (CMAKE_SIZEOF_VOID_P EQUAL 8)
        set(THIRD_PARTY_INSTALL_DIR "install64")
        set(EMBREE_BUILD_DIR "build64/Release")
    else ()
        set(THIRD_PARTY_INSTALL_DIR "install32")
        set(EMBREE_BUILD_DIR "build32/Release")
    endif ()
else ()
    set(STATIC_LIB_EXT ".a")
    set(THIRD_PARTY_INSTALL_DIR "install")
    set(EMBREE_BUILD_DIR "build")
endif ()

set(RA_UNITY_DESKTOP_BUILD ON)
if (IOS_DETECTED OR ANDROID)
    set(RA_UNITY_DESKTOP_BUILD OFF)
endif ()

set(RA_UNITY_ENABLE_REVERB_BAKING_DEFAULT ${RA_UNITY_DESKTOP_BUILD})
if (RA_UNITY_DESKTOP_BUILD AND APPLE AND NOT IOS_DETECTED)
    if (CMAKE_OSX_ARCHITECTURES)
        set(RA_UNITY_OSX_ARCHITECTURES "${CMAKE_OSX_ARCHITECTURES}")
    elseif (CMAKE_HOST_SYSTEM_PROCESSOR)
        set(RA_UNITY_OSX_ARCHITECTURES "${CMAKE_HOST_SYSTEM_PROCESSOR}")
    else ()
        set(RA_UNITY_OSX_ARCHITECTURES "")
    endif ()

    if (RA_UNITY_OSX_ARCHITECTURES MATCHES "(^|;)arm64($|;)")
        set(RA_UNITY_ENABLE_REVERB_BAKING_DEFAULT OFF)
    endif ()
endif ()

option(RA_UNITY_ENABLE_REVERB_BAKING
       "Build Unity reverb baking support backed by Embree/geometrical acoustics."
       ${RA_UNITY_ENABLE_REVERB_BAKING_DEFAULT})
option(RA_UNITY_ENABLE_SOUNDFIELD_RECORDING
       "Build Unity soundfield recording support backed by Ogg/Vorbis."
       ON)

if (NOT RA_UNITY_ENABLE_REVERB_BAKING)
    message(STATUS "Unity reverb baking support disabled for this build.")
endif ()

if (RA_UNITY_ENABLE_REVERB_BAKING AND NOT RA_UNITY_DESKTOP_BUILD)
    message(FATAL_ERROR
            "Unity reverb baking support is only available in desktop Unity builds.")
endif ()

if (BUILD_GEOMETRICAL_ACOUSTICS_TESTS AND NOT RA_UNITY_ENABLE_REVERB_BAKING)
    message(FATAL_ERROR
            "GEOMETRICAL_ACOUSTICS_TESTS require Unity reverb baking support. "
            "Re-enable RA_UNITY_ENABLE_REVERB_BAKING or use an x86_64 build.")
endif ()

set(LIBOGG_DIR "${PROJECT_SOURCE_DIR}/third_party/${THIRD_PARTY_INSTALL_DIR}" CACHE PATH "Path to libOgg installation")
set(LIBOGG_INCLUDE_DIR "${LIBOGG_DIR}/include")
set(LIBVORBIS_DIR "${PROJECT_SOURCE_DIR}/third_party/${THIRD_PARTY_INSTALL_DIR}" CACHE PATH "Path to libVorbis installation")
set(LIBVORBIS_INCLUDE_DIR "${LIBVORBIS_DIR}/include")
set(LIBEMBREE_DIR "${PROJECT_SOURCE_DIR}/third_party/embree" CACHE PATH "Path to libEmbree installation")
set(LIBEMBREE_INCLUDE_DIR "${LIBEMBREE_DIR}/include")
set(LIBOGG_SOURCE_DIR "${PROJECT_SOURCE_DIR}/third_party/ogg")
set(LIBVORBIS_SOURCE_DIR "${PROJECT_SOURCE_DIR}/third_party/vorbis")

if (WIN32)
    set(OGG_VORBIS_LIBRARY_IMPORTS
            "${LIBOGG_DIR}/lib/ogg.lib"
            "${LIBVORBIS_DIR}/lib/vorbis.lib"
            #"${LIBVORBIS_DIR}/lib/vorbisenc.lib"
            "${LIBVORBIS_DIR}/lib/vorbisfile.lib")
else ()
    set(OGG_VORBIS_LIBRARY_IMPORTS
            "${LIBOGG_DIR}/lib/libogg.a"
            "${LIBVORBIS_DIR}/lib/libvorbis.a"
            "${LIBVORBIS_DIR}/lib/libvorbisenc.a"
            "${LIBVORBIS_DIR}/lib/libvorbisfile.a")
endif ()

# Create STATIC IMPORTED library targets for static 3P dependencies.

# Embree's CMake config doesn't export all static libraries in its install target.
# (see https://github.com/embree/embree/issues/130)
# To statically link embree into the Unity plugin, all static libraries from
# ../third_party/embree/build are manually added to the "${TARGET}" target.
set(EMBREE_LIB_DIR "${LIBEMBREE_DIR}/${EMBREE_BUILD_DIR}")

if (RA_UNITY_DESKTOP_BUILD)
    if (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
        set(EXTERN_LIBS ${OGG_VORBIS_LIBRARY_IMPORTS})
    endif ()
    if (RA_UNITY_ENABLE_REVERB_BAKING)
        file(GLOB RA_UNITY_EMBREE_LIBS ABSOLUTE "${EMBREE_LIB_DIR}/*${STATIC_LIB_EXT}")
        list(APPEND EXTERN_LIBS ${RA_UNITY_EMBREE_LIBS})
    endif ()
endif ()

foreach (EXTERN_LIB ${EXTERN_LIBS})
    get_filename_component(EXTERN_LIB_FILENAME ${EXTERN_LIB} NAME)
    string(REPLACE "." "_" EXTERN_LIB_TARGETNAME ${EXTERN_LIB_FILENAME})
    string(TOUPPER ${EXTERN_LIB_TARGETNAME} EXTERN_LIB_TARGETNAME)
    add_library(${EXTERN_LIB_TARGETNAME} STATIC IMPORTED)
    set_target_properties(${EXTERN_LIB_TARGETNAME} PROPERTIES
            IMPORTED_LOCATION "${EXTERN_LIB}"
            )
endforeach ()

function(TargetLinkExternal3PStaticLibs TARGET)
    set(WHOLE_ARCHIVE_FLAGS "")
    foreach (EXTERN_LIB ${EXTERN_LIBS})
        get_filename_component(EXTERN_LIB_FILENAME ${EXTERN_LIB} NAME)
        string(REPLACE "." "_" EXTERN_LIB_TARGETNAME ${EXTERN_LIB_FILENAME})
        string(TOUPPER ${EXTERN_LIB_TARGETNAME} EXTERN_LIB_TARGETNAME)
        message(STATUS "Statically linking to: " ${EXTERN_LIB})
        if (MSVC)
            target_link_libraries("${TARGET}" ${EXTERN_LIB_TARGETNAME})
            set(WHOLE_ARCHIVE_FLAGS "${WHOLE_ARCHIVE_FLAGS} /WHOLEARCHIVE:\"${EXTERN_LIB_FILENAME}\"")
        elseif (APPLE)
            target_link_libraries("${TARGET}" ${EXTERN_LIB_TARGETNAME})
        else ()
            SET(WHOLE_ARCHIVE_BRACKET -Wl,--whole-archive ${EXTERN_LIB_TARGETNAME} -Wl,--no-whole-archive)
            target_link_libraries("${TARGET}" ${WHOLE_ARCHIVE_BRACKET})
        endif ()
    endforeach ()

    if (APPLE)
        set_target_properties("${TARGET}" PROPERTIES
                LINK_FLAGS "-Wl,-all_load"
                )
        if (NOT IOS_DETECTED)
            set_target_properties("${TARGET}" PROPERTIES
                    PREFIX "" SUFFIX ".bundle"
                    )
        endif (NOT IOS_DETECTED)
    elseif (MSVC)
        set_target_properties("${TARGET}" PROPERTIES
                LINK_FLAGS "/MANIFEST:NO ${WHOLE_ARCHIVE_FLAGS}"
                )
    endif ()
endfunction()

if (RA_UNITY_DESKTOP_BUILD AND RA_UNITY_ENABLE_REVERB_BAKING)
    set(RA_GEO_ACOUSTICS_SOURCES
            ${RA_SOURCE_DIR}/geometrical_acoustics/acoustic_listener.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/acoustic_ray.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/acoustic_ray.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/acoustic_source.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/collection_kernel.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/collection_kernel.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/estimating_rt60.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/estimating_rt60.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/impulse_response_computer.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/impulse_response_computer.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/mesh.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/parallel_for.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/parallel_for.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/path.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/path_tracer.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/path_tracer.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/proxy_room_estimator.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/proxy_room_estimator.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/reflection_kernel.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/reflection_kernel.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/sampling.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/scene_manager.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/scene_manager.h
            ${RA_SOURCE_DIR}/geometrical_acoustics/sphere.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/sphere.h
            ${RA_SOURCE_DIR}/utils/task_thread_pool.cc
            ${RA_SOURCE_DIR}/utils/task_thread_pool.h
            )

    add_library(GeometricalAcousticsObj OBJECT ${RA_GEO_ACOUSTICS_SOURCES})
    target_include_directories(GeometricalAcousticsObj PRIVATE ${RA_SOURCE_DIR})
    target_include_directories(GeometricalAcousticsObj PRIVATE ${LIBEMBREE_INCLUDE_DIR})
    target_compile_options(GeometricalAcousticsObj PRIVATE "-DEMBREE_STATIC_LIB")
endif ()

set(RA_UNITY_OGG_VORBIS_INCLUDE_DIRS)
set(RA_UNITY_OGG_VORBIS_OBJECTS)
if (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING AND RA_UNITY_DESKTOP_BUILD)
    list(APPEND RA_UNITY_OGG_VORBIS_INCLUDE_DIRS
            ${LIBVORBIS_INCLUDE_DIR}
            ${LIBOGG_INCLUDE_DIR})
elseif (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
    set(RA_UNITY_OGG_CONFIG_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/ogg/include")
    set(INCLUDE_INTTYPES_H 1)
    set(INCLUDE_STDINT_H 1)
    set(INCLUDE_SYS_TYPES_H 1)
    set(SIZE16 int16_t)
    set(USIZE16 uint16_t)
    set(SIZE32 int32_t)
    set(USIZE32 uint32_t)
    set(SIZE64 int64_t)
    set(USIZE64 uint64_t)
    configure_file(
            ${LIBOGG_SOURCE_DIR}/include/ogg/config_types.h.in
            ${RA_UNITY_OGG_CONFIG_INCLUDE_DIR}/ogg/config_types.h
            @ONLY)

    set(RA_UNITY_OGG_VORBIS_CODEC_SOURCES
            ${LIBOGG_SOURCE_DIR}/src/bitwise.c
            ${LIBOGG_SOURCE_DIR}/src/framing.c
            ${LIBVORBIS_SOURCE_DIR}/lib/mdct.c
            ${LIBVORBIS_SOURCE_DIR}/lib/smallft.c
            ${LIBVORBIS_SOURCE_DIR}/lib/block.c
            ${LIBVORBIS_SOURCE_DIR}/lib/envelope.c
            ${LIBVORBIS_SOURCE_DIR}/lib/window.c
            ${LIBVORBIS_SOURCE_DIR}/lib/lsp.c
            ${LIBVORBIS_SOURCE_DIR}/lib/lpc.c
            ${LIBVORBIS_SOURCE_DIR}/lib/analysis.c
            ${LIBVORBIS_SOURCE_DIR}/lib/synthesis.c
            ${LIBVORBIS_SOURCE_DIR}/lib/psy.c
            ${LIBVORBIS_SOURCE_DIR}/lib/info.c
            ${LIBVORBIS_SOURCE_DIR}/lib/floor1.c
            ${LIBVORBIS_SOURCE_DIR}/lib/floor0.c
            ${LIBVORBIS_SOURCE_DIR}/lib/res0.c
            ${LIBVORBIS_SOURCE_DIR}/lib/mapping0.c
            ${LIBVORBIS_SOURCE_DIR}/lib/registry.c
            ${LIBVORBIS_SOURCE_DIR}/lib/codebook.c
            ${LIBVORBIS_SOURCE_DIR}/lib/sharedbook.c
            ${LIBVORBIS_SOURCE_DIR}/lib/lookup.c
            ${LIBVORBIS_SOURCE_DIR}/lib/bitrate.c
            ${LIBVORBIS_SOURCE_DIR}/lib/vorbisenc.c
            ${LIBVORBIS_SOURCE_DIR}/lib/vorbisfile.c)
    add_library(OggVorbisCodecObj OBJECT ${RA_UNITY_OGG_VORBIS_CODEC_SOURCES})
    set_target_properties(OggVorbisCodecObj PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_include_directories(OggVorbisCodecObj PRIVATE
            ${LIBOGG_SOURCE_DIR}/include
            ${RA_UNITY_OGG_CONFIG_INCLUDE_DIR}
            ${LIBVORBIS_SOURCE_DIR}/include
            ${LIBVORBIS_SOURCE_DIR}/lib)

    list(APPEND RA_UNITY_OGG_VORBIS_INCLUDE_DIRS
            ${LIBOGG_SOURCE_DIR}/include
            ${RA_UNITY_OGG_CONFIG_INCLUDE_DIR}
            ${LIBVORBIS_SOURCE_DIR}/include)
    list(APPEND RA_UNITY_OGG_VORBIS_OBJECTS $<TARGET_OBJECTS:OggVorbisCodecObj>)
endif ()

if (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
    set(RA_OGG_RECORDER_SOURCES
            ${RA_SOURCE_DIR}/utils/ogg_vorbis_recorder.cc
            ${RA_SOURCE_DIR}/utils/ogg_vorbis_recorder.h
            ${RA_SOURCE_DIR}/utils/ogg_vorbis_audio_stream.cc
            ${RA_SOURCE_DIR}/utils/ogg_vorbis_audio_stream.h
            ${RA_SOURCE_DIR}/utils/vorbis_stream_encoder.cc
            ${RA_SOURCE_DIR}/utils/vorbis_stream_encoder.h
            )
    add_library(OggRecorderObj OBJECT ${RA_OGG_RECORDER_SOURCES})
    target_include_directories(OggRecorderObj PRIVATE ${RA_SOURCE_DIR})
    target_include_directories(OggRecorderObj PRIVATE ${RA_UNITY_OGG_VORBIS_INCLUDE_DIRS})
endif ()

set(UNITY_PLUGIN_SDK_DIR "${PROJECT_SOURCE_DIR}/third_party/nativeaudioplugins" CACHE PATH "Path to Unity Native Audio Plugins SDK")

set(RA_UNITY_SOURCE_DIR "${PROJECT_SOURCE_DIR}/platforms/unity")
if (NOT RA_UNITY_DESKTOP_BUILD)
    set(RA_UNITY_SOURCES
            $<TARGET_OBJECTS:ResonanceAudioObj>
            $<TARGET_OBJECTS:SadieHrtfsObj>
            $<TARGET_OBJECTS:PffftObj>
            ${RA_UNITY_SOURCE_DIR}/unity_nativeaudioplugins.h
            ${RA_UNITY_SOURCE_DIR}/unity_nativeaudioplugins.cc
            ${RA_UNITY_SOURCE_DIR}/unity.h
            ${RA_UNITY_SOURCE_DIR}/unity.cc
            )
    if (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
        list(APPEND RA_UNITY_SOURCES
                $<TARGET_OBJECTS:OggRecorderObj>
                ${RA_UNITY_OGG_VORBIS_OBJECTS})
    endif ()
else ()
    set(RA_UNITY_SOURCES
            $<TARGET_OBJECTS:ResonanceAudioObj>
            $<TARGET_OBJECTS:SadieHrtfsObj>
            $<TARGET_OBJECTS:PffftObj>
            ${RA_UNITY_SOURCE_DIR}/unity_nativeaudioplugins.h
            ${RA_UNITY_SOURCE_DIR}/unity_nativeaudioplugins.cc
            ${RA_UNITY_SOURCE_DIR}/unity.h
            ${RA_UNITY_SOURCE_DIR}/unity.cc
            )

    if (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
        list(APPEND RA_UNITY_SOURCES
                $<TARGET_OBJECTS:OggRecorderObj>
                ${RA_UNITY_OGG_VORBIS_OBJECTS})
    endif ()

    if (RA_UNITY_ENABLE_REVERB_BAKING)
        list(APPEND RA_UNITY_SOURCES
                $<TARGET_OBJECTS:GeometricalAcousticsObj>
                ${RA_UNITY_SOURCE_DIR}/unity_reverb_computer.h
                ${RA_UNITY_SOURCE_DIR}/unity_reverb_computer.cc)
    else ()
        list(APPEND RA_UNITY_SOURCES
                ${RA_UNITY_SOURCE_DIR}/unity_reverb_computer.h
                ${RA_UNITY_SOURCE_DIR}/unity_reverb_computer_stub.cc)
    endif ()
endif ()

# Unity plugins on iOS link statically, all others dynamically.
if (IOS_DETECTED)
    add_library(audiopluginresonanceaudio STATIC ${RA_UNITY_SOURCES})
else ()
    add_library(audiopluginresonanceaudio SHARED ${RA_UNITY_SOURCES})
endif ()

set(PFFFT_INCLUDE_DIR ${PFFFT_DIR})
target_include_directories(audiopluginresonanceaudio PRIVATE ${UNITY_PLUGIN_SDK_DIR})
target_include_directories(audiopluginresonanceaudio PRIVATE ${RA_SOURCE_DIR})
target_include_directories(audiopluginresonanceaudio PRIVATE ${EIGEN3_INCLUDE_DIR}/)
target_include_directories(audiopluginresonanceaudio PRIVATE ${PFFFT_INCLUDE_DIR}/)
if (RA_UNITY_DESKTOP_BUILD AND RA_UNITY_ENABLE_REVERB_BAKING)
    target_include_directories(audiopluginresonanceaudio PRIVATE ${LIBEMBREE_INCLUDE_DIR})
endif ()
if (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
    target_include_directories(audiopluginresonanceaudio PRIVATE ${RA_UNITY_OGG_VORBIS_INCLUDE_DIRS})
    target_compile_definitions(audiopluginresonanceaudio PRIVATE RA_UNITY_ENABLE_SOUNDFIELD_RECORDING=1)
endif ()
if (MSVC)
    target_sources(audiopluginresonanceaudio PUBLIC ${RA_UNITY_SOURCE_DIR}/unity_win.def)
endif (MSVC)

TargetLinkExternal3PStaticLibs(audiopluginresonanceaudio)
if (RA_UNITY_ENABLE_SOUNDFIELD_RECORDING)
    find_package(Threads REQUIRED)
    target_link_libraries(audiopluginresonanceaudio Threads::Threads)
endif ()
if (MSVC)
    # Embree pulls in WinSock32
    target_link_libraries(audiopluginresonanceaudio wsock32 ws2_32)
endif (MSVC)

set(UNITY_INSTALL_DIR "${INSTALL_DIR}/unity/Assets/ResonanceAudio/Plugins/")
set(INSTALL_BIN_DIR "")
if (MSVC)
    if (CMAKE_SIZEOF_VOID_P EQUAL 8)
        set(INSTALL_BIN_DIR "x86_64")
    else ()
        set(INSTALL_BIN_DIR "x86")
    endif ()
elseif (ANDROID)
    if ("${ANDROID_ABI}" MATCHES "armeabi-v7a")
        set(INSTALL_BIN_DIR "Android/libs/armeabi-v7a")
    elseif ("${ANDROID_ABI}" MATCHES "x86")
        set(INSTALL_BIN_DIR "Android/libs/x86")
    elseif ("${ANDROID_ABI}" MATCHES "arm64-v8a")
        set(INSTALL_BIN_DIR "Android/libs/arm64-v8a")
    elseif ("${ANDROID_ABI}" MATCHES "x86_64")
        set(INSTALL_BIN_DIR "Android/libs/x86_64")
    endif ()
elseif (APPLE)
    if (IOS_DETECTED)
        set(INSTALL_BIN_DIR "iOS")
    else ()
        if (CMAKE_OSX_ARCHITECTURES)
            set(INSTALL_BIN_DIR "${CMAKE_OSX_ARCHITECTURES}")
            string(REPLACE ";" "_" INSTALL_BIN_DIR "${INSTALL_BIN_DIR}")
        elseif (CMAKE_HOST_SYSTEM_PROCESSOR)
            set(INSTALL_BIN_DIR "${CMAKE_HOST_SYSTEM_PROCESSOR}")
        else ()
            set(INSTALL_BIN_DIR "x86_64")
        endif ()
    endif ()
elseif (UNIX)
    set(INSTALL_BIN_DIR "x86_64")
endif ()

install(TARGETS audiopluginresonanceaudio
        LIBRARY DESTINATION "${UNITY_INSTALL_DIR}/${INSTALL_BIN_DIR}/"
        ARCHIVE DESTINATION "${UNITY_INSTALL_DIR}/${INSTALL_BIN_DIR}/"
        RUNTIME DESTINATION "${UNITY_INSTALL_DIR}/${INSTALL_BIN_DIR}/")
install(DIRECTORY ${RA_UNITY_SOURCE_DIR}/UnityIntegration/Assets DESTINATION "${INSTALL_DIR}/unity")
install(DIRECTORY ${RA_UNITY_SOURCE_DIR}/UnityIntegration/ProjectSettings DESTINATION "${INSTALL_DIR}/unity")

if (BUILD_GEOMETRICAL_ACOUSTICS_TESTS)
    set(RA_GEO_ACOUSTICS_TESTS
            ${RA_SOURCE_DIR}/geometrical_acoustics/acoustic_ray_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/acoustic_source_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/collection_kernel_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/estimating_rt60_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/impulse_response_computer_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/path_tracer_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/proxy_room_estimator_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/reflection_kernel_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/scene_manager_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/sphere_test.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/test_util.cc
            ${RA_SOURCE_DIR}/geometrical_acoustics/test_util.h
            )

    # Unit test target
    add_executable(RAGeometricAcousticsUnitTests ${RA_GEO_ACOUSTICS_TESTS}
            $<TARGET_OBJECTS:gtest>
            $<TARGET_OBJECTS:ResonanceAudioObj>
            $<TARGET_OBJECTS:SadieHrtfsObj>
            $<TARGET_OBJECTS:PffftObj>
            $<TARGET_OBJECTS:GeometricalAcousticsObj>)
    # Link test executable against gtest & gtest_main
    TargetLinkExternal3PStaticLibs(RAGeometricAcousticsUnitTests)

    target_include_directories(RAGeometricAcousticsUnitTests PRIVATE ${PROJECT_SOURCE_DIR}/resonance_audio/)
    target_include_directories(RAGeometricAcousticsUnitTests PRIVATE ${LIBEMBREE_INCLUDE_DIR})
    target_include_directories(RAGeometricAcousticsUnitTests PRIVATE "${GTEST_DIR}/googlemock/")
    target_include_directories(RAGeometricAcousticsUnitTests PRIVATE "${GTEST_DIR}/googlemock/include")
    target_include_directories(RAGeometricAcousticsUnitTests PRIVATE "${GTEST_DIR}/googletest/")
    target_include_directories(RAGeometricAcousticsUnitTests PRIVATE "${GTEST_DIR}/googletest/include")

    if (NOT WIN32)
        find_package(Threads REQUIRED)
        target_link_libraries(RAGeometricAcousticsUnitTests pthread)
    endif (NOT WIN32)
    if (MSVC)
        # Embree pulls in WinSock32
        target_link_libraries(RAGeometricAcousticsUnitTests wsock32 ws2_32)
    elseif (UNIX)
        target_link_libraries(RAGeometricAcousticsUnitTests ${CMAKE_DL_LIBS})
    endif ()

    add_test(NAME runRAGeometricAcousticsUnitTest COMMAND $<TARGET_FILE:RAGeometricAcousticsUnitTests>)
    add_custom_command(
            TARGET RAGeometricAcousticsUnitTests
            COMMENT "Run geometric acoustics tests"
            POST_BUILD
            COMMAND RAGeometricAcousticsUnitTests
    )
endif (BUILD_GEOMETRICAL_ACOUSTICS_TESTS)
