#!/bin/bash

_run_sh_autocomplete() {
    local cur words
    _init_completion || return

    local areas="manipulation navigation hri vision integration frida_interfaces display realsense roudi"
    local inputs="--stop --down"
    local tasks="--hric --ppc --gpsr --dlc --restaurant --finals --safety --il"
    local flags="--build --build-image --recreate --down --stop --help -h -d --upload-image --clean --clean-interfaces"
    
    # Add area specific flags
    case "${words[1]}" in
        hri)
            flags="$flags --download-model --regenerate-db --build-proto --backup"
            ;;
        display)
            flags="$flags --backup"
            ;;
        manipulation)
            flags="$flags --teleop"
            ;;
        --il)
            flags="$flags --xbox"
            ;;
        integration)
            # TODO: add other important scripts
            flags="$flags --test-hri --demo-becas --demo-roborregosday"
            ;;
    esac

    local options
    case ${COMP_CWORD} in
        1)
            options="$areas $inputs $tasks"
            ;;
        2)
            options="$tasks"
            ;;
        *)  
            options=""
            ;;
    esac
    
    COMPREPLY=( $(compgen -W "$options $flags" -- "$cur") )
}

complete -F _run_sh_autocomplete ./run.sh
complete -F _run_sh_autocomplete ./scripts/status.sh

# To use this script:
# Source this script in your terminal: `source auto-complete.sh` or 
# add it to your shell's configuration file (e.g., ~/.bashrc or ~/.bash_profile).

_initiate_sh_autocomplete() {
    local cur words
    _init_completion || return

    local tasks="--gpsr --hric --ppc --storing-groceries --finals"
    local flags="--build --recreate --zed --integration"

    local options
    case ${COMP_CWORD} in
        1)
            options="$tasks"
            ;;
        *)
            options="$flags"
            ;;
    esac

    COMPREPLY=( $(compgen -W "$options" -- "$cur") )
}

complete -F _initiate_sh_autocomplete ./initiate.sh
