#! /usr/bin/env bash

###############################################################################
# Copyright 2024 The Apollo Authors. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################

set -e

# Check if in the apollo docker environment.
if [[ "${APOLLO_IN_DOCKER}" != "true" ]]; then
    echo "Not in apollo docker environment."
    exit 1
fi

# File path to the .workspace.json.
json_file=".workspace.json"
# Default workroot directory.
APOLLO_ENV_ROOT=${APOLLO_ENV_WORKROOT:-/apollo}
# Global array for the module directories.
modules=("modules/control" "modules/planning")

# Priority from big to small.
repository_names=("apollo-sweeper" "rd-beta-sweeper" "apollo-universe" "apollo-core" "rd-beta-park" "rd-beta")


# define colors.
RED='\033[0;31m'
GREEN='\033[0;32m'
NC='\033[0m' # No Color.

# Encapsulate color output function.
function echo_red() {
  echo -e "${RED}$1${NC}"
}

function echo_green() {
  echo -e "${GREEN}$1${NC}"
}

# Print separator lines.
function echo_separator() {
  local text="$1"
  local color="$2"
  
  local cols="${COLUMNS:-$(tput cols)}"
  local separator
  separator=$(printf '%*s' "$cols" '' | tr ' ' '-')

  # Output according to color parameters.
  if [ "$color" == "red" ]; then
    echo_red "$separator"
    echo_red "$text"
    echo_red "$separator"
  elif [ "$color" == "green" ]; then
    echo_green "$separator"
    echo_green "$text"
    echo_green "$separator"
  else
    echo "$separator"
    echo "$text"
    echo "$separator"
  fi
}

# Function to create a temporary directory.
function generate_temp_dir() {
    local timestamp=$(date +%Y%m%d%H%M%S%N)
    local pid=$$
    local random=$RANDOM
    local base_path="$APOLLO_ENV_ROOT"

    TEMP_DIR="${base_path}/temp_${timestamp}_${pid}_${random}"
}

# Function to find directories containing 'cyberfile.xml'.
function find_xml_dirs() {
    local all_dirs=""
    local found_one=false  # Flag to check if at least one file is found.

    cd "$APOLLO_ENV_ROOT" || { echo_red "Failed to change directory to $APOLLO_ENV_ROOT"; exit 1; }

    # Loop through each module directory using the global array.
    for module in "${modules[@]}"; do
        # Check if 'cyberfile.xml' exists directly in the module directory.
        if [[ -f "$module/cyberfile.xml" ]]; then
            # If found, use the module directory itself
            all_dirs="$all_dirs $module"
            found_one=true
        else
            # If not found, look for 'cyberfile.xml' in subdirectories.
            local subdirs=$(find -L "$module" -type f -name 'cyberfile.xml' -exec dirname {} \;)
            if [[ -n $subdirs ]]; then
                found_one=true
                for subdir in $subdirs; do
                    all_dirs="$all_dirs $subdir"
                done
            fi
        fi
    done

    # If no 'cyberfile.xml' was found in any of the modules, exit the function early.
    if [[ $found_one == false ]]; then
        return 0
    fi

    # Trim leading and trailing spaces and return the result.
    all_dirs=$(echo $all_dirs | xargs)
    echo $all_dirs
    return 0
}

# Install jq.
function install_jq_if_needed() {
    if ! type jq > /dev/null; then
        echo "jq is not installed. Trying to install..."
        
        if [ "$(expr substr $(uname -s) 1 5)" == "Linux" ]; then
            # Linux
            if type apt-get > /dev/null; then
                sudo apt-get update
                sudo apt-get install -y jq
            elif type yum > /dev/null; then
                sudo yum install -y jq
            else
                echo_red "Package manager not found. Please install jq manually."
                exit 1
            fi
        else
            echo_red "Unsupported OS. Please install jq manually."
            exit 1
        fi
    fi
}

function extract_version() {

    cd "$APOLLO_ENV_ROOT" || { echo_red "Failed to change directory to $APOLLO_ENV_ROOT"; exit 1; }
    # Define local variables.
    local filename=""

    # Use jq to parse JSON directly.
    for repo_name in "${repository_names[@]}"; do
        # Extract the version using jq by matching the repository name.
        filename=$(jq -r --arg rn "$repo_name" '.repositories[] | select(.name == $rn) | .version' "$json_file")
        
        # Check if we found a version and return it.
        if [[ -n $filename ]]; then
            if [[ "$repo_name" == "apollo-core" ]]; then
                echo "$filename"
            else
                echo "${repo_name}-${filename}"
            fi
            return 0
        fi
    done

    # If no version is found for the given repository names.
    echo "No matching version found for the specified repository names."
    return 1
}

function check_result() {
    if [[ "$APOLLO_ENV_ROOT" == "/apollo" && -d "$TEMP_DIR" ]]; then
        rm -rf "$TEMP_DIR"
    fi
    if [ $1 -ne 0 ]; then
        echo_red "$2"
        exit 1
    fi
}

function prepare_buildtool_conf() {
    echo "[compile]" > .buildtool.conf
    echo "march=-mavx2" >> .buildtool.conf
}

function get_valid_modules_conf_path() {
    # Add the APOLLO_RUNTIME_PATH prefix to each value and concatenate into another variable.

    # Set default value for APOLLO_RUNTIME_PATH if it is not set
    if [ -z "$APOLLO_RUNTIME_PATH" ]; then
        echo "APOLLO_RUNTIME_PATH is not set. Defaulting to /apollo."
        APOLLO_RUNTIME_PATH="/apollo"
    fi

    valid_apollo_modules_str=""

    for module in "${modules[@]}"; do
        full_path="$APOLLO_RUNTIME_PATH/$module"
        if [ -e "$full_path" ]; then
            valid_apollo_modules_str+="$module "
        fi
    done
    apollo_modules_str=${valid_apollo_modules_str% }
}

function pack_and_rename() {
    if [[ "$APOLLO_ENV_ROOT" == "/apollo" ]]; then
        if [ -f "$APOLLO_ENV_ROOT/release.tar.gz" ]; then
            mkdir -p "$TEMP_DIR"
            tar -xzf "$APOLLO_ENV_ROOT/release.tar.gz" -C "$TEMP_DIR"
            json_file="${TEMP_DIR}/.workspace.json"
            version=$(extract_version)
            check_result $? "No supported version found for planning and control modules."
        else
            echo_red "File $APOLLO_ENV_ROOT/release.tar.gz not found."
            exit 1
        fi
    fi
    new_filename="$APOLLO_ENV_ROOT/release_${version}.tar.gz"
    if [ -f "$new_filename" ]; then
        rm "$new_filename"
        echo_separator "Existing file $new_filename deleted."
    fi

    if [ -f "$APOLLO_ENV_ROOT/release.tar.gz" ]; then
        tar -czhf "$new_filename" -C "$APOLLO_RUNTIME_PATH" $apollo_modules_str -C "$APOLLO_ENV_ROOT" release.tar.gz
        echo_separator "Packaging is complete, please check $new_filename, do not modify the file name (prefixes are allowed), and upload it through Online Workbench." "green"
    else
        echo_red "File release.tar.gz not found."
        exit 1
    fi
}

function pack_and_rename_for_no_release() {
    new_filename="$APOLLO_ENV_ROOT/release_${version}.tar.gz"
    if [ -f "$new_filename" ]; then
        rm "$new_filename"
        echo_separator "Existing file $new_filename deleted."
    fi
    tar -czhf "$new_filename" -C "$APOLLO_RUNTIME_PATH" $apollo_modules_str
    echo_separator "Packaging is complete, please check $new_filename, do not modify the file name (prefixes are allowed), and upload it through Online Workbench." "green"
}

function compile() {
    echo_separator "Start Compiling" "green"
    cd "$APOLLO_ENV_ROOT" || { echo_red "Failed to change directory to $APOLLO_ENV_ROOT"; exit 1; }
    prepare_buildtool_conf
    if [ "$APOLLO_ENV_ROOT" = "/apollo" ]; then
        if [ -n "$cyber_arg" ]; then
            bash apollo.sh build_pkg $cyber_arg
        fi
        bash apollo.sh build_pkg planning
        bash apollo.sh build_pkg control
        for module in "${arguments_list[@]}"; do
            if [ -d "modules/$module" ]; then
                bash apollo.sh build_pkg $module
            fi
        done
    else
        if [ -n "$cyber_arg" ]; then
            buildtool build -p $cyber_arg
        fi
        buildtool build -p $modules_str
    fi
    echo_separator "Compile finished" "green"
}

function package() {
    echo_separator "Start Packing" "green"
    cd "$APOLLO_ENV_ROOT" || { echo_red "Failed to change directory to $APOLLO_ENV_ROOT"; exit 1; }
    if [ -n "$cyber_arg" ]; then
        buildtool release -o -p $cyber_arg $result
    else
        buildtool release -o -p $result
    fi
    pack_and_rename
}

# Main script starts here.

# Function to display help information.
function show_help() {
  echo_green "Usage: simpackgen [-p value] [-h] [--help] [arguments...]"
  echo
  echo_green "Description:"
  echo "  By default, no parameters are required. The planning and control modules are packaged by default if you have."
  echo "  If you do not have code in your workspace, the planning and control configurations will be packaged directly."
  echo
  echo_green "Options:"
  echo "  -h, --help      Display this help message and exit"
  echo "  -p value        Add additional module compilation output. Multiple selections are allowed, separated by spaces, e.g., [-p prediction common]"
  echo
  echo_green "Examples:"
  echo "  1. simpackgen"
  echo "  2. simpackgen -p prediction common"
}

function get_opt() {
    # Initialize the variable to hold the value of -p
    param_value=""
    additional_modules=false

    # Parse command-line options using getopts
    while getopts ":p:h-:" opt; do
    case ${opt} in
        p )
        additional_modules=true
        param_value=$OPTARG
        ;;
        h )
        show_help
        exit 0
        ;;
        - )
        case "${OPTARG}" in
            help)
            show_help
            exit 0
            ;;
            *)
            echo_red "Invalid option: --${OPTARG}" >&2
            exit 1
            ;;
        esac
        ;;
        \? )
        echo_red "Invalid option: -$OPTARG" >&2
        exit 1
        ;;
        : )
        echo_red "Option -$OPTARG requires an argument." >&2
        exit 1
        ;;
    esac
    done

    if [ "$additional_modules" = true ]; then
        # Shift the processed options away
        shift $((OPTIND - 1))

        # Capture the parameter and its value, and all remaining arguments into a list
        arguments_list=("$param_value" "$@")

        if [[ " ${arguments_list[@]} " =~ " cyber " ]]; then
            cyber_arg="cyber"
            arguments_list=(${arguments_list[@]/$cyber_arg/})
        fi

        # Prefix the arguments in arguments_list with "modules/"
        prefixed_arguments_list=("${arguments_list[@]/#/modules/}")

        # Add the prefixed arguments to the modules array
        modules+=("${prefixed_arguments_list[@]}")
    fi
}

function main() {
    get_opt "$@"

    install_jq_if_needed

    # Concatenate the modules array into a single variable, separated by spaces.
    modules_str="${modules[*]}"

    get_valid_modules_conf_path

    # Only used in /apollo
    generate_temp_dir

    result=$(find_xml_dirs)
    check_result $? "Error finding package."
    if [ -z "$result" ]; then
        case $APOLLO_ENV_ROOT in
            "/apollo")
                # If there is no planning and control in the source mode, it will definitely be wrong.
                echo_red "The current directory does not meet the requirements."
                ;;
            "/apollo_workspace")
                echo_separator "No relevant code was found, so the planning and control config file was packaged directly." "green"
                version=$(extract_version)
                check_result $? "No supported version found for planning and control modules."
                pack_and_rename_for_no_release
                ;;
            *)
                echo_red "The current directory does not meet the requirements."
                ;;
        esac
    else
        echo_separator "Directories found: $result, Start packing work..." "green"
        case $APOLLO_ENV_ROOT in
            "/apollo")
                compile
                package
                ;;
            "/apollo_workspace")
                version=$(extract_version)
                check_result $? "No supported version found for planning and control modules."
                echo_separator "Upgrade buildtool" "green"
                buildtool upgrade
                compile
                package
                ;;
            *)
                echo_red "The current directory does not meet the requirements."
                ;;
        esac
    fi
}

main "$@"