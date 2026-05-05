// Copyright 2017 Google Inc. All rights reserved.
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
using System.Collections;
using System.Collections.Generic;
using System.IO;

#if UNITY_EDITOR
using UnityEditor;
#endif

/// Resonance Audio listener component that enhances AudioListener to provide advanced spatial audio
/// features.
///
/// There should be only one instance of this which is attached to the AudioListener's game object.
[AddComponentMenu("ResonanceAudio/ResonanceAudioListener")]
[RequireComponent(typeof(AudioListener))]
[ExecuteInEditMode]
public class ResonanceAudioListener : MonoBehaviour {
  /// Global gain in decibels to be applied to the processed output.
  [Tooltip("Sets the global gain for all spatialized audio sources. Can be used to adjust the " +
           "overall output volume.")]
  public float globalGainDb = 0.0f;

  /// Global layer mask to be used in occlusion detection.
  [Tooltip("Sets the global layer mask for occlusion detection.")]
  public LayerMask occlusionMask = -1;

  /// Stereo speaker mode toggle.
  [Tooltip("Disables HRTF-based rendering and force stereo-panning only rendering for all " +
           "spatialized audio sources. This mode is recommended only when the audio output is " +
           "routed to a stereo loudspeaker configuration.")]
  public bool stereoSpeakerModeEnabled = false;

  /// Denotes whether the soundfield should be recorded in a seamless loop.
  [Tooltip("Sets whether the recorded soundfield clip should be saved as a seamless loop.")]
  public bool recorderSeamless = false;

  /// Target tag for spatial audio sources to be recorded into soundfield.
  [Tooltip("Specify by tag which spatialized audio sources will be recorded. Choose " +
           "\"Untagged\" to include all enabled spatialized audio sources in the scene.")]
  public string recorderSourceTag = "Untagged";

  /// Ambisonics order for soundfield recording, determines number of recording channels.
  [Tooltip("Specify the Ambisonics order for soundfield recording (0-3). " +
           "This will set the number of recorded channels.")]
  public int recorderAmbisonicsOrder = 1;

  /// Native recorder ring buffer duration in seconds.
  [Tooltip("Sets the duration of the native recording ring buffer in seconds.")]
  public float recorderRingBufferDuration = 1.0f;

  /// Seamless loop crossfade duration in seconds.
  [Tooltip("Sets the crossfade duration used when saving seamless loop recordings.")]
  public float recorderCrossfadeDuration = 0.02f;

  /// Flag to automatically start recording when entering Play Mode.
  [Tooltip("Sets whether recording should start automatically when " +
           "entering Play Mode.")]
  public bool recorderAutoStart = false;

  /// Is currently recording soundfield?
  public bool IsRecording { get; private set; }

  /// Has recorded yet unsaved soundfield data?
  public bool HasRecordedData { get; private set; }

  /// Current native recorder status.
  public ResonanceAudio.RecordingStatus RecorderStatus { get; private set; }

  /// Number of recording buffers dropped by the native recorder.
  public ulong DroppedRecordingBufferCount { get; private set; }

  /// Whether the native recorder has dropped any recording buffers.
  public bool RecorderOverflowed { get; private set; }

#pragma warning disable 0414  // private variable assigned but is never used.
  [SerializeField, HideInInspector]
  private float recorderMaxTime = 0.0f;
#pragma warning restore 0414

#pragma warning disable 0414  // private variable assigned but is never used.
  // Denotes whether the soundfield recorder foldout should be expanded.
  [SerializeField]
  private bool recorderFoldout = false;
#pragma warning restore 0414

  // List of target spatial audio sources to be recorded.
  private List<AudioSource> recorderTaggedSources = null;

  // Record start time in seconds.
  private double recorderStartTime = 0.0;

  // Final output path selected before the native recorder is initialized.
  private string recorderTargetFilePath = null;

  // Asset-relative output path used by the editor importer.
  private string recorderRelativeClipPath = null;

  void OnEnable() {
    IsRecording = false;
    HasRecordedData = false;
    RecorderStatus = ResonanceAudio.RecordingStatus.Ok;
    DroppedRecordingBufferCount = 0;
    RecorderOverflowed = false;
    recorderStartTime = 0.0;
    recorderTargetFilePath = null;
    recorderRelativeClipPath = null;

    if (Application.isEditor && !Application.isPlaying) {
      recorderTaggedSources = new List<AudioSource>();
    }
  }

  void OnDisable() {
    if (IsRecording) {
      // Stop soundfield recorder.
      StopSoundfieldRecorder();
      Debug.LogWarning("Soundfield recording is stopped.");
    }

    // Trigger saving to file when returning from Play Mode.
    if (Application.isPlaying && HasRecordedData) {
      WriteSoundfieldRecordingToFile();
    }
  }

  void Start() {
    // Init soundfield recorder when Play Mode starts.
    if (Application.isPlaying && recorderAutoStart) {
      StartSoundfieldRecorder();
    }
  }

  void Update() {
    if (Application.isEditor && !Application.isPlaying && !IsRecording) {
      // Update soundfield recorder properties.
      UpdateTaggedSources();
    } else {
      // Update global properties.
      ResonanceAudio.UpdateAudioListener(this);
    }

    if (IsRecording || HasRecordedData) {
      UpdateRecorderStatus();
    }
  }

  /// Returns the current record duration in seconds.
  public double GetCurrentRecordDuration() {
    if (IsRecording) {
      double currentTime = AudioSettings.dspTime;
      return currentTime - recorderStartTime;
    }
    return 0.0;
  }

  /// Starts soundfield recording.
  public void StartSoundfieldRecorder() {
    if (IsRecording) {
      Debug.LogWarning("Soundfield recording is already in progress.");
      return;
    }

    if (!InitSoundFieldRecorder()) {
      return;
    }

    recorderStartTime = AudioSettings.dspTime;

    // Sources need to be played explicitly only in edit mode.
    if (!Application.isPlaying) {
      for (int i = 0; i < recorderTaggedSources.Count; ++i) {
        if (recorderTaggedSources[i].playOnAwake) {
          recorderTaggedSources[i].PlayScheduled(recorderStartTime);
        }
      }
    }

    IsRecording = ResonanceAudio.StartRecording();
    if (!IsRecording) {
      Debug.LogError("Failed to start soundfield recording.");
      UpdateRecorderStatus();
      IsRecording = false;

      if (!Application.isPlaying) {
        StopTaggedSources();
      }
      recorderTargetFilePath = null;
      recorderRelativeClipPath = null;
    }
  }

  /// Stops soundfield recording
  public void StopSoundfieldRecorder()
  {
    if (!IsRecording) {
      Debug.LogWarning("No recording taking place.");
      return;
    }

    recorderStartTime = GetCurrentRecordDuration();
    IsRecording = false;

    if (!ResonanceAudio.StopRecording()) {
      Debug.LogError("Failed to stop soundfield recording.");
      return;
    }

    HasRecordedData = true;

    if (!Application.isPlaying) {
      StopTaggedSources();
    }

    WriteSoundfieldRecordingToFile();
  }

  /// Stops soundfield recording and saves the recorded data into target file path.
  private void WriteSoundfieldRecordingToFile() {
    if (!HasRecordedData) {
      Debug.LogWarning("No recorded soundfield was found.");
      return;
    }

    bool writeSucceeded = ResonanceAudio.WriteRecording();
    UpdateRecorderStatus();

    if (!writeSucceeded) {
      Debug.LogError("Writing recording failed: " + recorderTargetFilePath +
                     " (" + RecorderStatus + ").");
    } else {
#if UNITY_EDITOR
      AssetDatabase.Refresh();
      AudioImporter importer = (AudioImporter)AssetImporter.GetAtPath(recorderRelativeClipPath);
      if (importer != null) {
        importer.ambisonic = true;
        AssetDatabase.ImportAsset(recorderRelativeClipPath);
      }
#else
      Debug.Log("Soundfield recording saved to: " + recorderTargetFilePath);
#endif
    }

    ReportRecorderStatus();
    HasRecordedData = false;
    recorderStartTime = 0.0;
    recorderTargetFilePath = null;
    recorderRelativeClipPath = null;
  }

  private static string CreateRecordingFileName() {
    return DateTime.Now.ToString("yyyy-MM-dd-HH-mm-ss") + ".ogg";
  }

  // Initialize the sound field recorder with current parameters.
  private bool InitSoundFieldRecorder() {
    if (!SelectRecordingFilePath()) {
      return false;
    }

    bool result = ResonanceAudio.InitRecording(recorderTargetFilePath, recorderAmbisonicsOrder,
                                               recorderSeamless, recorderRingBufferDuration,
                                               recorderCrossfadeDuration);
    UpdateRecorderStatus();

    if (!result) {
      Debug.LogError("Failed to initialize soundfield recorder.");
    }

    return result;
  }

  // Selects the final recording file path before the native recorder starts.
  private bool SelectRecordingFilePath() {
    string fileName = CreateRecordingFileName();
#if UNITY_EDITOR
    recorderRelativeClipPath =
        EditorUtility.SaveFilePanelInProject("Save Soundfield Recording", fileName, "ogg", null);
    if (string.IsNullOrEmpty(recorderRelativeClipPath)) {
      recorderTargetFilePath = null;
      return false;
    }

    string projectFolderPath =
        Application.dataPath.Substring(0, Application.dataPath.IndexOf("Assets"));
    recorderTargetFilePath = Path.Combine(projectFolderPath, recorderRelativeClipPath);
#else
    if (!Directory.Exists(Application.persistentDataPath)) {
      Directory.CreateDirectory(Application.persistentDataPath);
    }
    recorderTargetFilePath = Path.Combine(Application.persistentDataPath, fileName);
    recorderRelativeClipPath = null;
#endif
    return true;
  }

  // Updates status fields exposed to scripts and the inspector.
  private void UpdateRecorderStatus() {
    RecorderStatus = ResonanceAudio.GetRecordingStatus();
    DroppedRecordingBufferCount = ResonanceAudio.GetRecordingDroppedBufferCount();
    RecorderOverflowed = ResonanceAudio.GetRecordingOverflowed();
  }

  // Reports non-fatal recording conditions to the user.
  private void ReportRecorderStatus() {
    if (RecorderStatus == ResonanceAudio.RecordingStatus.ShortRecordingSavedWithoutSeamless) {
      Debug.LogWarning("Soundfield recording was shorter than the requested crossfade duration " +
                       "and was saved without seamless looping.");
    }

    if (RecorderOverflowed || DroppedRecordingBufferCount > 0) {
      Debug.LogWarning("Soundfield recording dropped " + DroppedRecordingBufferCount +
                       " buffer(s). The saved file may contain gaps.");
    }
  }

  // Updates the list of the target spatial audio sources to be recorded.
  private void UpdateTaggedSources() {
    if (recorderTaggedSources == null) {
      recorderTaggedSources = new List<AudioSource>();
    }
    recorderTaggedSources.Clear();
    var sources = GameObject.FindObjectsOfType<AudioSource>();
    for (int i = 0; i < sources.Length; ++i) {
      // Untagged is treated as *all* spatial audio sources in the scene.
      if ((recorderSourceTag == "Untagged" || sources[i].tag == recorderSourceTag) &&
          sources[i].enabled && sources[i].spatialize) {
        recorderTaggedSources.Add(sources[i]);
      }
    }
  }

  // Stops all sources in the list of tagged record sources.
  private void StopTaggedSources() {
    if (recorderTaggedSources == null) {
      return;
    }
    for (int i = 0; i < recorderTaggedSources.Count; ++i) {
      recorderTaggedSources[i].Stop();
    }
  }
}
