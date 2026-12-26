# Optional compatibility helper for CLI tools in older SIM workflows.
# stack_master now configures its own launch process for sim:=true.
_jsnd_load_sim_env() {
    local repo ws deps
    repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)" || return 1
    ws="$repo"
    if [[ ! -f "$ws/install/local_setup.bash" && "$repo" == */racing_stack ]]; then
        ws="${repo%/racing_stack}"
        ws="${ws%/src}"
    fi
    source /opt/ros/jazzy/setup.bash || return 1
    source "$ws/install/local_setup.bash" || return 1

    # On the local CUDA installation, the executable and its Python package
    # live together outside the ROS install prefix. No CUDA overlay is required.
    deps="$HOME/.local/share/jsnd-cuda/python"
    if [[ -d "$deps" ]]; then
        case ":${PYTHONPATH:-}:" in
            *":$deps:"*) ;;
            *) export PYTHONPATH="$deps${PYTHONPATH:+:$PYTHONPATH}" ;;
        esac
        if ! command -v xacro >/dev/null && [[ -x "$deps/bin/xacro" ]]; then
            export PATH="$deps/bin:$PATH"
        fi
    fi
    if ! command -v xacro >/dev/null; then
        echo "SIM 실행에 xacro가 필요합니다. ros-jazzy-xacro 설치를 확인하세요." >&2
        return 1
    fi
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
    unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
    export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="file://$repo/stack_master/config/SIM/cyclonedds.xml"
    export RAYCASTER_DIR="$repo/race_utils/raycaster"
    export PYGLET_SHADOW_WINDOW=false OPENBLAS_NUM_THREADS=1
}
_jsnd_load_sim_env || { unset -f _jsnd_load_sim_env; return 1; }
unset -f _jsnd_load_sim_env
