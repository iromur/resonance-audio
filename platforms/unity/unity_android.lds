VERS_1.0 {
  # Export symbols required by Unity.
  global:
    # Export JNI symbols.
    SetListenerGain;
    SetListenerStereoSpeakerMode;
    SetRoomProperties;
    CreateResonanceAmbisonicsPlayer;
    DestroyResonanceAmbisonicsPlayer;
    ResonanceAmbisonicsPlayerPlay;
    ResonanceAmbisonicsPlayerStop;
    ResonanceAmbisonicsPlayerRewind;
    ResonanceAmbisonicsPlayerSetPlayback;
    ResonanceAmbisonicsPlayerSetRotation;
    ResonanceAmbisonicsPlayerGetDuration;
    ResonanceAmbisonicsPlayerGetChannelCount;
    ResonanceAmbisonicsPlayerGetSampleRate;
    InitSoundfieldRecorder;
    StartSoundfieldRecorder;
    StopSoundfieldRecorder;
    WriteSoundfieldRecordingToFile;
    GetSoundfieldRecorderStatus;
    GetSoundfieldRecorderDroppedBufferCount;
    GetSoundfieldRecorderOverflowed;
    SetRt60ValuesAndProxyRoomProperties;

    UnityGetAudioEffectDefinitions;
  # Hide everything else.
  local:
    *;
};
