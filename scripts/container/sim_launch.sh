#!/usr/bin/env bash

source /workspace/scripts/container/source.sh

set -euo pipefail

# Sim settings and PX4 params; exported so PX4 sees the PX4_PARAM_* vars.
set -a
source /workspace/config/sim/sim.env
set +a

PX4_AUTOPILOT_DIR="${PX4_AUTOPILOT_DIR:-/opt/PX4-Autopilot}"
HEADLESS="${HEADLESS:-1}"
: "${PX4_MODEL:?PX4_MODEL must be set in config/sim/sim.env}"
: "${MICRO_XRCE_AGENT_PORT:?MICRO_XRCE_AGENT_PORT must be set in config/sim/sim.env}"

pids=()
noise_models=

cleanup() {
    trap - INT TERM EXIT
    if ((${#pids[@]})); then
        kill "${pids[@]}" 2>/dev/null || true
        if [[ -n "${noise_models}" ]]; then
            # Headless Gazebo can stall while shutting down its renderer.
            for ((attempt = 0; attempt < 50; attempt++)); do
                mapfile -t running < <(jobs -pr)
                ((${#running[@]})) || break
                sleep 0.1
            done
            if ((${#running[@]})); then
                kill -KILL "${running[@]}" 2>/dev/null || true
            fi
        fi
        wait "${pids[@]}" 2>/dev/null || true
    fi
    if [[ -n "${noise_models}" ]]; then
        rm -rf -- "${noise_models}"
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Validate even when the stock (unseeded) launch is selected.
outages_enabled="$(python3 -c 'import sys; sys.path.insert(0, "/workspace/scripts/container"); from sensor_outages import outage_plan; import os; print("enabled" if outage_plan(os.environ) else "")')"

if [[ -n "${SIM_NOISE_SEED:-}" ]]; then
    sitl_build="${PX4_AUTOPILOT_DIR}/build/px4_sitl_default"
    world="${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.sdf"
    # The generated PX4 environment supplies stock assets and Gazebo plugins.
    set +u
    source "${sitl_build}/rootfs/gz_env.sh"
    set -u
    if [[ ! -f "${world}" ]]; then
        world="${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.sdf"
    fi
    if [[ ! -f "${world}" ]]; then
        echo "Gazebo world file not found: ${world}" >&2
        exit 1
    fi

    noise_models="$(mktemp -d)"
    python3 /workspace/scripts/container/sensor_noise.py "${PX4_GZ_MODELS}" "${noise_models}" \
        "${SIM_NOISE_SEED}" /workspace/config/sim/models "${SIM_DEPTH_STDDEV}" "${SIM_GYRO_STDDEV}" \
        "${SIM_ACCEL_STDDEV}" "${SIM_GPS_STDDEV}" "${SIM_RANGE_STDDEV}"
    export GZ_SIM_RESOURCE_PATH="${noise_models}:${GZ_SIM_RESOURCE_PATH}"
    if [[ -n "${outages_enabled}" ]]; then
        export SIM_OUTAGE_REPORT="${SIM_OUTAGE_REPORT:-/tmp/swathline-outages-$$.json}"
        python3 -u /workspace/scripts/container/sensor_outages.py &
        pids+=("$!")
    fi
    if [[ -f "/workspace/config/sim/models/${PX4_SIM_MODEL}/model.sdf" ]]; then
        export PX4_GZ_MODELS="${noise_models}"
    fi
    airframes=("${sitl_build}/etc/init.d-posix/airframes/"*"_${PX4_MODEL}")
    if ((${#airframes[@]} != 1)) || [[ ! -f "${airframes[0]}" ]]; then
        echo "Expected one PX4 airframe for ${PX4_MODEL}" >&2
        exit 1
    fi
    airframe="${airframes[0]##*/}"
    export PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART="${airframe%%_*}"
    gz_args=(--seed "${SIM_NOISE_SEED}" -r -s)
    if [[ "${HEADLESS}" != "0" ]]; then
        gz_args+=(--headless-rendering)
    fi
    gz sim "${gz_args[@]}" "${world}" &
    pids+=("$!")
    if [[ "${HEADLESS}" == "0" ]]; then
        gz sim -g &
        pids+=("$!")
    fi
fi

MicroXRCEAgent udp4 -p "${MICRO_XRCE_AGENT_PORT}" &
pids+=("$!")

if [[ -n "${SIM_NOISE_SEED:-}" ]]; then
    "${sitl_build}/bin/px4" -d -w "${PX4_SIM_WORK_DIR:-${sitl_build}/rootfs}" "${sitl_build}/etc" &
elif [[ "${HEADLESS}" == "0" ]]; then
    (unset HEADLESS; make -C "${PX4_AUTOPILOT_DIR}" px4_sitl "${PX4_MODEL}") &
else
    HEADLESS=1 make -C "${PX4_AUTOPILOT_DIR}" px4_sitl "${PX4_MODEL}" &
fi
pids+=("$!")

wait -n "${pids[@]}"
