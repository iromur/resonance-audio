// Copyright 2026 Google Inc. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

using UnityEngine;
using System;
using System.IO;

/// Plays seekable AmbiX Ogg/Vorbis soundfields through the native Resonance Audio renderer.
[AddComponentMenu("ResonanceAudio/ResonanceAmbisonicsPlayer")]
public class ResonanceAmbisonicsPlayer : MonoBehaviour {
  [Tooltip("Path to a seekable AmbiX Ogg/Vorbis file. Relative paths are resolved against " +
           "StreamingAssets when Path Relative To Streaming Assets is enabled.")]
  public string filePath = "";

  [Tooltip("Resolve relative file paths against Application.streamingAssetsPath.")]
  public bool pathRelativeToStreamingAssets = true;

  [Tooltip("Starts playback when the component starts.")]
  public bool playOnAwake = true;

  [Tooltip("Playback start time in seconds.")]
  public float startTime = 0.0f;

  [Tooltip("Playback end time in seconds. A value of 0 plays to the end of the file.")]
  public float endTime = 0.0f;

  [Tooltip("Playback speed multiplier. Negative values are clamped to 0.")]
  public float playbackSpeed = 1.0f;

  [Tooltip("Loops playback from End Time back to Start Time.")]
  public bool loop = false;

  [Range(0.0f, 1.0f)]
  [Tooltip("Linear playback volume.")]
  public float volume = 1.0f;

  /// Loaded stream duration in seconds.
  public float Duration { get; private set; }

  /// Loaded stream channel count.
  public int ChannelCount { get; private set; }

  /// Loaded stream sample rate.
  public int SampleRate { get; private set; }

  /// Returns whether the native player is currently initialized.
  public bool IsLoaded { get { return playerId != invalidPlayerId; } }

  private const int invalidPlayerId = -1;

  private int playerId = invalidPlayerId;
  private string loadedPath = "";
  private bool playRequested = false;
  private bool rewindRequested = false;

  private static readonly Matrix4x4 flipZ =
      Matrix4x4.Scale(new Vector3(1.0f, 1.0f, -1.0f));

  void OnEnable() {
    if (Application.isPlaying && playOnAwake) {
      playRequested = true;
    }
  }

  void Start() {
    if (playOnAwake) {
      Play();
    }
  }

  void Update() {
    if (!EnsurePlayer()) {
      return;
    }
    ApplyPlaybackState();
    ApplyRotation();
    if (rewindRequested) {
      ResonanceAudio.RewindAmbisonicsPlayer(playerId);
      rewindRequested = false;
    }
    if (playRequested) {
      ResonanceAudio.PlayAmbisonicsPlayer(playerId);
      playRequested = false;
    }
  }

  void OnDisable() {
    DestroyPlayer();
  }

  void OnDestroy() {
    DestroyPlayer();
  }

  /// Starts playback.
  public void Play() {
    playRequested = true;
    if (EnsurePlayer()) {
      ApplyPlaybackState();
      ApplyRotation();
      ResonanceAudio.PlayAmbisonicsPlayer(playerId);
      playRequested = false;
    }
  }

  /// Stops playback.
  public void Stop() {
    playRequested = false;
    if (playerId != invalidPlayerId) {
      ResonanceAudio.StopAmbisonicsPlayer(playerId);
    }
  }

  /// Rewinds playback to Start Time.
  public void Rewind() {
    rewindRequested = true;
    if (EnsurePlayer()) {
      ResonanceAudio.RewindAmbisonicsPlayer(playerId);
      rewindRequested = false;
    }
  }

  private bool EnsurePlayer() {
    string resolvedPath = ResolveFilePath();
    if (String.IsNullOrEmpty(resolvedPath)) {
      return false;
    }

    if (playerId != invalidPlayerId && loadedPath == resolvedPath) {
      return true;
    }

    DestroyPlayer();
    playerId = ResonanceAudio.CreateAmbisonicsPlayer(resolvedPath);
    if (playerId == invalidPlayerId) {
      return false;
    }

    loadedPath = resolvedPath;
    Duration = ResonanceAudio.GetAmbisonicsPlayerDuration(playerId);
    ChannelCount = ResonanceAudio.GetAmbisonicsPlayerChannelCount(playerId);
    SampleRate = ResonanceAudio.GetAmbisonicsPlayerSampleRate(playerId);
    return true;
  }

  private void DestroyPlayer() {
    if (playerId == invalidPlayerId) {
      return;
    }
    ResonanceAudio.DestroyAmbisonicsPlayer(playerId);
    playerId = invalidPlayerId;
    loadedPath = "";
    Duration = 0.0f;
    ChannelCount = 0;
    SampleRate = 0;
  }

  private string ResolveFilePath() {
    if (String.IsNullOrEmpty(filePath)) {
      return "";
    }
    if (!pathRelativeToStreamingAssets || Path.IsPathRooted(filePath) ||
        filePath.IndexOf("://", StringComparison.Ordinal) >= 0) {
      return filePath;
    }
    return Path.Combine(Application.streamingAssetsPath, filePath);
  }

  private void ApplyPlaybackState() {
    ResonanceAudio.UpdateAmbisonicsPlayerPlayback(
        playerId, Mathf.Max(0.0f, startTime), Mathf.Max(0.0f, endTime),
        Mathf.Max(0.0f, playbackSpeed), loop, Mathf.Max(0.0f, volume));
  }

  private void ApplyRotation() {
    Matrix4x4 transformMatrix =
        flipZ * Matrix4x4.TRS(Vector3.zero, transform.localRotation, Vector3.one) * flipZ;
    Vector3 forward = transformMatrix.GetColumn(2);
    Vector3 upwards = transformMatrix.GetColumn(1);
    ResonanceAudio.UpdateAmbisonicsPlayerRotation(
        playerId, Quaternion.LookRotation(forward, upwards));
  }
}
