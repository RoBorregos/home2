#!/bin/bash

# Default instructions content
DEFAULT_CONTENT="You are an expert developer on this project.
Before writing code, ALWAYS read the docs/ai/ files relevant to the task for general information (architecture, tech stack, coding standards), and the README of every area you will touch: vision/README.md, hri/README.md, navigation/README.md, manipulation/README.md, task_manager/README.md, simulation/frida_gz_sim/README.md, simulation/frida_task_sim/README.md or docker/README.md, plus the README of the package if it has one.
ALWAYS follow the architecture of the area. This is even more important than the code itself: before adding a node, script, or interface, extend what already exists.
ALWAYS write the code with the smallest diff possible.
Before doing anything on the Orins (the robot computers), read the skill docs/ai/skills/orin/SKILL.md.
If the user asks for night or unsupervised work, read the skill docs/ai/skills/unsupervised-session/SKILL.md and follow it."

function show_usage() {
    echo "Usage: $0 [agent_type]"
    echo "Agent types: claude, gemini, copilot, custom"
}

function create_file() {
    local path=$1
    local dir=$(dirname "$path")
    
    if [ "$dir" != "." ]; then
        mkdir -p "$dir"
    fi

    echo "$DEFAULT_CONTENT" > "$path"
    echo "Successfully created agent instructions at: $path"
}

AGENT_TYPE=$1

if [ -z "$AGENT_TYPE" ]; then
    echo "Select the agent you want to set up instructions for:"
    echo "1) Claude (CLAUDE.md)"
    echo "2) Gemini (GEMINI.md)"
    echo "3) Copilot (.github/copilot-instructions.md)"
    echo "4) Custom file"
    echo "5) Exit"
    read -p "Enter choice [1-5]: " choice

    case $choice in
        1) AGENT_TYPE="claude" ;;
        2) AGENT_TYPE="gemini" ;;
        3) AGENT_TYPE="copilot" ;;
        4) AGENT_TYPE="custom" ;;
        5) exit 0 ;;
        *) echo "Invalid choice"; exit 1 ;;
    esac
fi

case $AGENT_TYPE in
    claude)
        create_file "CLAUDE.md"
        ;;
    gemini)
        create_file "GEMINI.md"
        ;;
    copilot)
        create_file ".github/copilot-instructions.md"
        ;;
    custom)
        read -p "Enter custom file path: " CUSTOM_PATH
        if [ -z "$CUSTOM_PATH" ]; then
            echo "Path cannot be empty."
            exit 1
        fi
        create_file "$CUSTOM_PATH"
        ;;
    *)
        show_usage
        exit 1
        ;;
esac
