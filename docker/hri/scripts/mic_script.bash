#!/bin/bash

# Nombre de los dispositivos
# The ReSpeaker's source suffix depends on the active profile (e.g. analog-surround-21), so match its prefix.
MIC_NAME=$(pactl list short sources | awk '/alsa_input.usb-SEEED_ReSpeaker/ {print $2; exit}')
# Orin's own aux jack (48 kHz); the ReSpeaker only plays 16 kHz, which muffles the voice.
SPEAKER_NAME="alsa_output.platform-sound.analog-stereo"

# Verifica y cambia la fuente de audio solo si el micrófono está disponible
if [ -n "$MIC_NAME" ]; then
    CURRENT_SOURCE=$(pactl info | grep "Default Source" | awk -F": " '{print $2}')
    [ "$CURRENT_SOURCE" != "$MIC_NAME" ] && pactl set-default-source "$MIC_NAME"
fi

# Verifica y cambia la salida de audio solo si el altavoz está disponible
if pactl list sinks | grep -q "$SPEAKER_NAME"; then
    CURRENT_SINK=$(pactl info | grep "Default Sink" | awk -F": " '{print $2}')
    [ "$CURRENT_SINK" != "$SPEAKER_NAME" ] && pactl set-default-sink "$SPEAKER_NAME"
    # The codec boots with the jack muted; >100% is digital gain and clips (TTS is tuned for 100%).
    amixer -c APE -q cset name='CVB-RT HP Channel Switch' on,on
    pactl set-sink-volume "$SPEAKER_NAME" 100%
fi
