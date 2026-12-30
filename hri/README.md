# Human Robot Interaction (HRI)

## Tree structure

```bash
home2/
│
│frida_constants/ # Constants for the project
├──data/ # Files with information like names and objects
├──frida_constants/
│   └──hri_constants.py # Constants such as topic names and other values
│
│frida_interfaces/ # Contains the ROS interfaces for the project
├──hri/
│   ├──action/
│   ├──msg/
│   └──srv/
│
│hri/
├──proto_interfaces/ # Protocol Buffer interfaces (gRPC services)
│   ├──proto_interfaces/ 
│   │   ├──__init__.py
│   │   ├──speech_pb2.py # Generated Speech messages
│   │   ├──speech_pb2_grpc.py # Generated Speech service stubs
│   │   ├──tts_pb2.py # Generated TTS messages
│   │   ├──tts_pb2_grpc.py # Generated TTS service stubs
│   │   ├──speech.proto # Speech service definition
│   │   └──tts.proto # TTS service definition
│   ├──setup.py 
│   ├──pyproject.toml 
│   └──README.md 
│
├──microservices/ # Independent gRPC microservices
│   ├──stt/ # Speech-To-Text microservice
│   │   ├──faster-whisper-streaming.py # STT server (gRPC, port 50051)
│   │   ├──faster_whisper_backend.py 
│   │   ├──transcriber_faster_whisper.py 
│   │   ├──base.py 
│   │   ├──models/ # Cached ML models
│   │   └──speech/ # Shared utilities
│   ├──tts/ # Text-To-Speech microservice
│   │   ├──kokoro-tts.py # TTS server (gRPC, port 50050)
│   │   └──audios/ # Generated audio cache
│
├──packages/ # ROS packages for the project
│   ├──display/
│   │   ├──launch/
│   │   │   ├──display_launch.py # Launches the PyQt display UI (default), `task` arg selects the view
│   │   │   └──display_launch_backup.py # Legacy Next.js display (rosbridge + web_video_server), used with --backup
│   │   ├──scripts/
│   │   │   └──display_ui.py # PyQt5 display: per-task windows (gpsr, hric, laundry, ppc, restaurant, storing_groceries, default)
│   │   └──display/ # Legacy Next.js app, kept as the --backup fallback
│   ├──embeddings/
│   │   ├──config/ # ROS launch configs. REPLACE keyword uses hri_constants.py values
│   │   ├──embeddings/
│   │   │   └──dataframes/ # Json files with data
│   │   ├──launch/ # ROS launch files
│   │   │   └──embeddings_launch.py # Launches knowledge base node
│   │   └──scripts/ # Classes, functions and nodes
│   ├──nlp/
│   │   ├──assets/ # Persists models
│   │   ├──config/ # ROS launch configs. REPLACE keyword uses hri_constants.py values
│   │   ├──launch/ # ROS launch files
│   │   │   ├──extract_data_launch.py # Launches extract data node
│   │   │   └──nlp_launch.py # Launches NLP nodes
│   │   ├──nlp/
│   │   │   └──assets/
│   │   │       ├──data_extraction_priority.py
│   │   │       ├──dialogs.py # Prompts
│   │   │       └──schemas.py
│   │   ├──scripts/ # ROS nodes
│   │   └──test/ # ROS nodes
│   └──speech/
│       ├──assets/
│       │   ├──downloads/ # Persists models
│       │   │   └──offline_voice/ # Gets created on run.sh for TTS
│       │   │       ├──audios/ # Persists .wav files
│       │   │       ├──model/ # Persists model
│       │   │       └──audio_cache.json/ # Maps texts to audio files
│       │   └──oww/ # Open Wake Word models
│       ├──config/ # ROS launch configs. REPLACE keyword uses hri_constanst.py values
│       ├──debug/ # Scripts for debugging
│       ├──launch/ # ROS launch files
│       │   ├──devices_launch.py # Launches speech nodes
│       │   └──hri_launch.py # Launches both NLP and Speech nodes
│       ├──scripts/ # ROS nodes (hear_streaming, say, etc.)
│       ├──speech/ # Static util functions
│       ├──CMakeLists.txt # Description of compilation of the package
│       └──package.xml # Declare dependencies of the package
│
└──requirements/ # Python dependencies for the project
    ├──speech.txt 
    ├──stt.txt 
    ├──tts.txt 
    ├──nlp.txt
    └──postgres.txt
```

## Setup speech default sink and source

Sinks and sources are the audio devices that pulseaudio uses to play and record audio. Setting the default sink and source is useful to make sure that the audio is played and recorded from the correct device.

```bash
# Set default sink
nano ~/.config/pulse/default.pa
# Add the following line

# Respeaker 4 mic array
set-default-source alsa_input.usb-SEEED_ReSpeaker_4_Mic_Array__UAC1.0_-00.multichannel-input

# Frida's speaker
set-default-sink alsa_output.usb-GeneralPlus_USB_Audio_Device-00.analog-stereo

# Restart pulseaudio (add to .bashrc)
pulseaudio -k && pulseaudio --start
```

## Speech pipeline

### audio_capturer.py

Captures raw audio in chunks and publishes it.

### noise_cancellation.py

Handles real-time neural noise suppression (DeepFilterNet) for the keyword spotters. The STT path does not use it: per-chunk DeepFilterNet removed speech that Whisper needed.

### voice_detection.py

Silero VAD on the raw audio. Forwards speech to `/hri/vadAudioChunk` with 0.5 s of pre-roll, publishes `/hri/voice_activity` True at the start and False after `VAD_SILENCE_LIMIT` (1.5 s) of silence. Muted while the robot talks (`/saying`).

### kws_oww.py

Uses Open Wake Word to detect keywords such as "Frida".

### hear_streaming.py

Streams the VAD audio to the gRPC STT service and publishes partial transcripts. A goal ends on the first of: end of speech (`/hri/voice_activity` False, plus any extra `silence_time`), no speech within `start_silence_time`, transcript unchanged for `TRANSCRIPT_STALL` while background voice continues, or the goal timeout. On a normal end it half-closes the stream and returns the server's final pass.

### faster-whisper-streaming.py

Serves gRPC server and defines Transcribe function which performs STT using faster-whisper and returns feedback live. When the client half-closes, it transcribes the whole utterance once more and sends that as the last response. `--vad_threshold` sets the Silero filter before Whisper (default 0.5).

```mermaid
flowchart TD
    ad[audio_capturer] -->|publish| rac(/hri/rawAudioChunk)
    rac -->|subscribe| nc[noise_cancellation]
    nc -->|publish| pac(/hri/processedAudioChunk)
    pac -->|subscribe| kws[kws_oww]
    kws -->|publish| oww(/speech/oww)
    rac -->|subscribe| vd[voice_detection]
    vd -->|publish| vac(/hri/vadAudioChunk)
    vd -->|publish| va(/hri/voice_activity)
    vac -->|subscribe| hs[hear_streaming]
    va -->|subscribe| hs
    hs -->|publish| rc(/speech/raw_command)
    hs -->|SpeechStream| stt[faster-whisper-streaming]
    stt -->|Feedback & Result| hs
```

## Testing the project

Most of the final commands will be executed using `run.sh`. However, here are some testing commands:

```bash
# Launch HRI (includes speech, and nlp)
ros2 launch speech hri_launch.py

# Speech (Remember to start the stt docker before, this is done automatically if running the hri docker compose file)
ros2 launch speech devices_launch.py

# Say something
ros2 service call /hri/speech/speak frida_interfaces/srv/Speak "{text: \"Go to the kitchen and grab cookies\", speed : 1.0}"

# Extract data from a sentence
ros2 service call /hri/nlp/data_extractor frida_interfaces/srv/ExtractInfo "{full_text: 'Hello, my name is Oscar', data: 'name'}"

# Is positive
ros2 service call /hri/nlp/is_positive frida_interfaces/srv/IsPositive "{text: 'I confirm'}"

# Is negative
ros2 service call /hri/nlp/is_negative frida_interfaces/srv/IsNegative "{text: 'Incorrect'}"

# Rag question
ros2 service call /hri/rag/answer_question frida_interfaces/srv/AnswerQuestion "
question: 'What time is it'
topk: 10
threshold: 0.0
knowledge_type: []
"

# Hear something
ros2 service call /hri/speech/STT frida_interfaces/srv/STT {}

# Interact with robot's display

# Simulate hear text
ros2 topic pub /speech/raw_command std_msgs/msg/String '{data: "hello"}' -1

# Simulate the robot saying something
ros2 topic pub /speech/text_spoken std_msgs/msg/String '{data: "My name is Frida"}' -1

# Simulate keyword detection
ros2 topic pub /hri/speech/oww std_msgs/msg/String '{data: "Frida"}' -1

# Simulate voice activity
ros2 topic pub /AudioState std_msgs/msg/String '{data: "listening"}' -1

ros2 topic pub /hri/speech/vad std_msgs/msg/Float32 '{data: 0.8}' -1

# Stop voice simulation
ros2 topic pub /AudioState std_msgs/msg/String '{data: "idle"}' -1

# Simulate sending a question to the display
ros2 topic pub /hri/display/frida_questions std_msgs/msg/String '{data: "What is your favorite color?"}' -1

# Verify that the answer is received
ros2 topic echo /hri/display/answers


# Switch display view
# The PyQt display window opens automatically with the right task view — no manual step needed.

# Launch a task with display
./run.sh hri --<task_name>

# Example: Launch GPSR with display
./run.sh hri --gpsr

# To run just the display standalone against a chosen view:
ros2 launch display display_launch.py task:=<task_name>
# Valid tasks: default, gpsr, hric, laundry, ppc, restaurant, storing_groceries

# Fall back to the legacy Next.js display (kept as a backup, not deleted) instead
# of the default PyQt UI:
./run.sh hri --<task_name> --backup
ros2 launch display display_launch_backup.py
```

## Other useful commands

Source the environment (this is automatically done in the .bashrc)

```bash
# Inside home2-hri-ros container
source /workspace/install/setup.bash
```

Build the hri packages (this is automatically done in `hri-ros.yaml` docker compose file)

```bash
# Inside home2-hri-ros container
colcon build --symlink-install --packages-select task_manager frida_interfaces frida_constants speech nlp embeddings
```

Enable file permissions for the current user, this is useful if there is a mismatch between the user in the container and the user in the host.

```bash
# pwd -> home2
sudo chown -R $(id -u):$(id -g) .
```

### Debug speech devices

Sinks (Speakers)

```bash
# See default sink
pactl info | grep "Default Sink"
# Set default sink
pactl set-default-sink <index>
# List all sinks
pactl list short sinks
```

Sources (Microphones)

```bash
# See default source
pactl info | grep "Default Source"
# Set default source
pactl set-default-source <index>
# List all source
pactl list short sources
```

### Speaker

If the speaker isn't loud, make sure to increase the volume level in the device that controls the speaker.

```bash
amixer -D pulse sset Master 100%
```

### Database

Truncate each table that has a corresponding JSON file (where the filename matches the table name) in /workspace/src/hri/packages/embeddings/embeddings/dataframes/. Then, generate new embeddings/SQL dumps and insert them to restore or upgrade the DB.

The locations table is populated via `AREAS_SERVICE`, falling back to `navigation/packages/map_context/maps/areas/areas_<MAP_NAME>.json` if offline, or left unchanged if neither is available.

```bash
./run.sh hri --regenerate-db
```

## Download openwakeword base model

```
python3
import openwakeword
openwakeword.utils.download_models()
```

# Embeddings store

## PostgreSQL with PGVector

PostgreSQL is used to store the embeddings and the data extracted from the sentences. The `postgresql.yaml` file contains the configuration for the PostgreSQL container.
The `postgres_adapter.py` file contains the code to interact with the PostgreSQL database and store the embeddings. It mainly uses an embeddings model to generate embeddings from the text and store them in the database in the vector columns.

In order to interact directly with the database, you can use the `psql` command line tool in the container:

```bash
docker exec -it home2-hri-postgres psql -U rbrgs -d postgres
```

### Useful commands for `psql`:

```sql
-- List all tables
\dt
```

```sql
ivan@ivan:~/home2/docker/hri$ docker exec -it home2-hri-postgres psql -U rbrgs -d postgres
psql (17.4 (Debian 17.4-1.pgdg120+2))
Type "help" for help.

postgres=# \dt
            List of relations
 Schema |      Name       | Type  | Owner
--------+-----------------+-------+-------
 public | actions         | table | rbrgs
 public | command_history | table | rbrgs
 public | items           | table | rbrgs
 public | knowledge       | table | rbrgs
 public | locations       | table | rbrgs
(5 rows)

postgres=#
```

```sql
-- List all columns in a table
\d <table_name>
```

```sql
SELECT * FROM <table_name>;
```
