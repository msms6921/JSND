#!/bin/bash
set -eo pipefail
root=$PWD
work=$root/build/paper
mkdir -p "$work"
exec 8>"$work/build.lock"
flock -n 8 || { echo '다른 논문 실험이 실행 중입니다.' >&2; exit 1; }
export ACADOS_SOURCE_DIR="$root/build/mpcc_deps/acados"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH"
export TERA_PATH="$work/t_renderer"
export GIT_TERMINAL_PROMPT=0
rev=e26ab16fc73a554a1773cc3c491f7b8a848cb935
if [[ ! -d "$work/l4acados/.git" ]]; then
    git init -q "$work/l4acados"
    git -C "$work/l4acados" fetch --depth 1 https://github.com/IntelligentControlSystems/l4acados.git "$rev"
    git -C "$work/l4acados" checkout --detach FETCH_HEAD
fi
[[ $(git -C "$work/l4acados" rev-parse HEAD) == "$rev" ]] || { echo 'Unexpected L4acados revision' >&2; exit 1; }
if [[ ! -f "$TERA_PATH" ]]; then
    curl -fLsS --retry 2 https://github.com/acados/tera_renderer/releases/download/v0.2.0/t_renderer-v0.2.0-linux-amd64 -o "$TERA_PATH.part"
    mv "$TERA_PATH.part" "$TERA_PATH"
fi
echo "1973ddd1b536dcd4a059a22f7259c3b0e6b6c878cbfbe7e9b962eba195f361d9  $TERA_PATH" | sha256sum --check --status
chmod +x "$TERA_PATH"
if [[ ! -f "$work/deps/future_fstrings.py" ]]; then
    python3 -m pip install --no-deps --target "$work/deps" future-fstrings==1.2.0
fi
if [[ ! -d "$work/bagdeps/rosbags" ]]; then
    python3 -m pip install --no-deps --target "$work/bagdeps" rosbags==0.10.11 lz4==4.4.4 \
        zstandard==0.23.0 ruamel.yaml==0.18.10 typing_extensions==4.13.2
fi
export PYTHONPATH="$root:$work/l4acados/src:$work/deps:$work/bagdeps:$ACADOS_SOURCE_DIR/interfaces/acados_template:$PYTHONPATH"
cd "$work"
if [[ -n ${JSND_PAPER_MODE:-} ]]; then
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    exe="$root/install/jsnd_mpc/lib/jsnd_mpc/paper_controller"
    [[ -x "$exe" ]] || { echo "먼저 ./lsh build 를 실행하세요." >&2; exit 1; }
    case "$JSND_PAPER_MODE" in
        ros-test)
            export ROS_DOMAIN_ID=67 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
            export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
            export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface address='127.0.0.1'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><Tag>lsh_test_$$</Tag><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>"
            exec python3 -u -m learning_mpc.ros_test
            ;;
        shadow)
            export ROS_DOMAIN_ID=173 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
            export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET CYCLONEDDS_URI="file://$root/racing_stack/cyclonedds.xml"
            exec "$exe" --ros-args -p vehicle_profile:=jsnd_car -p virtual:=false -p sim:=false
            ;;
        active)
            exec ros2 launch stack_master race.launch.xml controller:=mpc mpc_backend:=paper \
                sim:=false localization:=pf virtual:=false vehicle_profile:=jsnd_car "map:=${1:?map required}"
            ;;
        *) exit 2 ;;
    esac
fi
if [[ ${1:-} == jsnd-offline ]]; then
    [[ $# == 1 || ( $# == 2 && $2 == verify ) ]] || { echo "사용법: ./lsh paper jsnd-offline [verify]" >&2; exit 2; }
    mkdir -p "$work/jsnd-offline"
    cd "$work/jsnd-offline"
    if [[ ${2:-} != verify ]]; then
        python3 -u -m learning_mpc.study.offline
    fi
    exec python3 -u -c 'import future_fstrings; future_fstrings.register(); from learning_mpc.study.gp_controller import run; run()'
fi
if [[ ${1:-} == check-map ]]; then
    exec python3 -u -m learning_mpc.check_map
fi
if [[ ${1:-} == plot ]]; then
    exec python3 -m learning_mpc.report
fi
if [[ ${1:-} == test ]]; then
    exec python3 -m unittest -v learning_mpc.tests learning_mpc.study.test_offline
fi
exec python3 -u -m learning_mpc "$@"
