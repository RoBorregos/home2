import os
from enum import Enum

SPEAK_SERVICE = "/hri/speech/speak"
STT_SERVICE_NAME = "/hri/speech/STT"
HOTWORD_SERVICE_NAME = "/hri/speech/hotword_service"
KEYWORD_TOPIC = "/hri/speech/kws"
EI_DETECTION_TOPIC = "/hri/speech/ei_detection"
# Arms/disarms the doorbell detector. It only listens while the robot waits at
# the door, so party speech outside that window and the robot's own audio cannot
# trigger a false door event.
DOORBELL_ARMED_TOPIC = "/hri/doorbell/armed"
USEFUL_AUDIO_TOPIC = "/hri/speech/useful_audio"
RAW_AUDIO_TOPIC = "/hri/rawAudioChunk"
PROCESSED_AUDIO_TOPIC = "/hri/processedAudioChunk"
VAD_AUDIO_TOPIC = "/hri/vadAudioChunk"
VOICE_ACTIVITY_TOPIC = "/hri/voice_activity"
COMMAND_INTERPRETER_SERVICE = "/hri/nlp/command_interpreter"
LLM_WRAPPER_SERVICE = "/hri/nlp/llm"
EXTRACT_DATA_SERVICE = "/hri/nlp/data_extractor"
IS_POSITIVE_SERVICE = "/hri/nlp/is_positive"
IS_NEGATIVE_SERVICE = "/hri/nlp/is_negative"
IS_COHERENT_SERVICE = "/hri/nlp/is_coherent"
CONVESATION_SERVICE = "/hri/nlp/conversation"
GRAMMAR_SERVICE = "/hri/nlp/grammar"
RAG_SERVICE = "/hri/rag/answer_question"
ADD_ENTRY_SERVICE = "/hri/embeddings/add_entry"
QUERY_ENTRY_SERVICE = "/hri/embeddings/query_entry"
FIND_CLOSEST_SERVICE = "/hri/embeddings/find_closest"
DISPLAY_IMAGE_TOPIC = "/hri/display/change_video"
DISPLAY_PUBLISHER = "/hri/display/frida_questions"
ANSWER_PUBLISHER = "/hri/display/answers"
RESPEAKER_LIGHT_TOPIC = "/hri/speech/respeaker/light"
RESPEAKER_DOA_TOPIC = "/hri/speech/respeaker/doa"
STT_ACTION_SERVER_NAME = "/hri/speech/STT_action_server"
START_BUTTON_CLIENT = "/hri/display/button_press"
SPEAKER_TEST_TOPIC = "/hri/display/speaker_test"
TASK_STATUS_TOPIC = "/hri/display/task_status"
GPSR_TASK_STEP_TOPIC = "/gpsr/display/task_step"
GPSR_COMMAND_INDEX_TOPIC = "/gpsr/display/command_index"
TASK_STEP_TOPIC = "/hri/display/task_step"
DISPLAY_CAPTURE_TOPIC = "/hri/display/capture"
DISPLAY_KEYWORD_TOPIC = "/hri/display/keyword"

GPSR_COMMANDS = {
    "go_to",
    "pick_object",
    "place_object",
    "say_with_context",
    "say",
    "answer_question",
    "get_visual_info",
    "give_object",
    "follow_person_until",
    "guide_person_to",
    "get_person_info",
    # "find_object",
    "count",
    "find_person",
    "find_person_by_name",
}


# Alias llama-server publishes for the general-purpose LLM, not a model version.
# Swapping models means changing LLAMA_MODEL_FILE, not this.
LLM_ALIAS = os.getenv("FRIDA_LLM_ALIAS", "frida-llm")


class MODEL(Enum):
    GRAMMAR = LLM_ALIAS
    LLM_WRAPPER = LLM_ALIAS
    IS_POSITIVE = LLM_ALIAS
    IS_NEGATIVE = LLM_ALIAS
    GENERIC_STRUCTURED_OUTPUT = LLM_ALIAS
    GENERATE_RESPONSE = LLM_ALIAS
    STRUCTURED_RESPONSE = LLM_ALIAS
    EXTRACT_INFO_REQUESTED = LLM_ALIAS
    GET_COMMANDS = LLM_ALIAS


class KNOWLEDGE_TYPE(Enum):
    TEC = "tec_knowledge"
    FRIDA = "frida_knowledge"
    ROBORREGOS = "roborregos_knowledge"


# OpenWakeWord
USE_OWW = True
SENSITIVITY_THRESHOLD = 0.2
threshold = 0.6

# Nlp
CATEGORIZE_IDK_THRESHOLD = 0.01

# STT
USEFUL_AUDIO_NODE_NAME = "useful_audio_node"
DEFAULT_HOTWORDS = "Frida, RoBorregos"
# Finals command phase: biases STT towards the command verbs
FINALS_HOTWORDS = "where is bring find look stop"


# Fundamental frequency range for human voice (Hz)
VOWEL_FREQ_LOW = 85
VOWEL_FREQ_HIGH = 255

# Local dataset of every listen (#1557), see docs/ai/hri_dataset.md
HRI_DATASET_ENABLED = True
HRI_DATASET_MAX_MB = 1000  # ~23 h of speech; after that only the text is saved
HRI_DATASET_MIN_FREE_GB = 5  # no audio is saved with less free disk than this

# HRI Subtask Manager
SKIP_CONFIRMATION_SIMILARITY_THRESHOLD = 0.7
SKIP_CONFIRMATION_CONFIDENCE_THRESHOLD = 0.7

# Confidence-calibrated clarification policy (#1384), see docs/ai/confidence_policy.md
# Per task: "legacy" (0.7/0.7 rule above), "binary" (accept/confirm), "three_way" (accept/repeat/confirm)
CONFIDENCE_POLICY = {"hric": "three_way", "default": "legacy"}
# Fall back to fuzzy/whole-transcription confidence when the extracted value is normalized ("coke" -> "Coca-Cola")
CONFIDENCE_FIX_MATCHING = True
CONFIDENCE_LOG_ENABLED = True
# p(correct) model, relative paths are resolved from frida_constants/data
CONFIDENCE_MODEL_PATH = "confidence_model.json"
# accept if p >= accept, ask to repeat if p < repeat, confirm otherwise
CONFIDENCE_THRESHOLDS = {"default": {"accept": 0.9, "repeat": 0.3}}
ASK_TO_REPEAT_TEXT = "Sorry, I couldn't hear you, could you repeat?"
TIMEOUT = 5.0
LOCATION_HOTWORDS_RETRY = 30.0  # s before asking nav for areas again after it failed
