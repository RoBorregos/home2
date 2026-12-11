#!/bin/bash

# Nombre de los dispositivos
# The ReSpeaker's source suffix depends on the active profile (e.g. analog-surround-21), so match its prefix.
MIC_NAME=$(pactl list short sources | awk '/alsa_input.usb-SEEED_ReSpeaker/ {print $2; exit}')
# ReSpeaker jack: the Orin's own aux jack gives no sound on this robot.
SPEAKER_NAME="alsa_output.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00.analog-stereo"

# Verifica y cambia la fuente de audio solo si el micrófono está disponible
if [ -n "$MIC_NAME" ]; then
    CURRENT_SOURCE=$(pactl info | grep "Default Source" | awk -F": " '{print $2}')
    [ "$CURRENT_SOURCE" != "$MIC_NAME" ] && pactl set-default-source "$MIC_NAME"
fi

# Verifica y cambia la salida de audio solo si el altavoz está disponible
if pactl list sinks | grep -q "$SPEAKER_NAME"; then
    CURRENT_SINK=$(pactl info | grep "Default Sink" | awk -F": " '{print $2}')
    [ "$CURRENT_SINK" != "$SPEAKER_NAME" ] && pactl set-default-sink "$SPEAKER_NAME"
    # >100% is digital gain and clips (TTS is tuned for 100%).
    pactl set-sink-volume "$SPEAKER_NAME" 100%
fi
