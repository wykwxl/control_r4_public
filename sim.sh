#!/usr/bin/env bash
# 功能与用途：项目统一命令入口，分发R4/R5步态、电机、吸盘、单足与双足联动和网页监控命令。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/version_common.sh"
action="${1:-help}"
[[ $# -eq 0 ]] || shift
# Explicit R4 selection is handled before the legacy eight-axis hardware routes.
case "${action}" in
    motor-stick)
        require_component "coordination/stick.py" "R5 continuous stick"
        PYTHONPATH="${IM6014_DIR}/suction/src:${IM6014_DIR}" exec python3 -m coordination.stick "$@" ;;
    motor-only)
        require_component "coordination/motor_only.py" "R5 independent motor control"
        PYTHONPATH="${IM6014_DIR}/suction/src:${IM6014_DIR}" exec python3 -m coordination.motor_only "$@" ;;
    turn30-v2)
        require_component "scripts/r5_turn30.py" "R5 one-cycle diagonal turn"
        exec python3 "${IM6014_DIR}/scripts/r5_turn30.py" "$@" ;;
    monitor)
        require_component "monitoring/cli.py" "R5 web monitor"
        exec python3 "${IM6014_DIR}/monitoring/cli.py" "$@" ;;
    combined)
        require_component "coordination/cli.py" "R5_1 combined control"
        exec python3 "${IM6014_DIR}/coordination/cli.py" "$@" ;;
    combined-free)
        require_component "coordination/free_cli.py" "R5 freely selected combined control"
        exec python3 "${IM6014_DIR}/coordination/free_cli.py" "$@" ;;
    combined-biped)
        require_component "coordination/biped_cli.py" "R5 diagonal-pair combined control"
        exec python3 "${IM6014_DIR}/coordination/biped_cli.py" "$@" ;;
    suction)
        require_component "suction/manual.py" "suction manual control"
        exec python3 "${IM6014_DIR}/suction/manual.py" "$@" ;;
    R5|R5_1|R5_2|R5_2-1)
        # R5 has its own model-family dispatcher. Missing profiles never
        # fall back to the existing R4 service or calibration.
        exec python3 "${IM6014_DIR}/embedded_sim/r5/run.py" "${action}" "$@" ;;
    R5*)
        echo "Unknown R5 selector: ${action}. Available: R5 (common), R5_1 (single-leg forward/turn), R5_2 (straight AntiFold), R5_2-1 (WSAD)." >&2
        exit 2 ;;
    R4*)
        r4_version="${action}"
        r4_action="${1:-help}"
        [[ $# -eq 0 ]] || shift
        case "${r4_version}" in
            R4|R4_1|R4_2|R4_2-1) ;;
            *) echo "Unknown R4 release: ${r4_version}. Available: R4 (shared hardware), R4_1, R4_2, R4_2-1." >&2; exit 2 ;;
        esac
        export IM6014_R4_VERSION="${r4_version}"
        r4_prefix="${r4_version,,}"
        if [[ "${r4_action}" == hw ]]; then
            exec python3 "${IM6014_DIR}/controllers/r4/service.py" "$@"
        fi
        if [[ "${r4_version}" == R4_2-1 ]]; then
            case "${r4_action}" in
                build) exec bash "${IM6014_DIR}/sim.sh" R4_1 build ;;
                help|--help|-h) exec python3 "${IM6014_DIR}/embedded_sim/r4/R4_2/R4_2-1/run.py" help ;;
                model|preview|gait|prepare|export) exec python3 "${IM6014_DIR}/embedded_sim/r4/R4_2/R4_2-1/run.py" "${r4_action}" "$@" ;;
                *) echo "R4_2-1: offline model/preview/gait/prepare/export; motion requires hw run. No automatic compiler or motor access." >&2; exit 2 ;;
            esac
        fi
        if [[ "${r4_version}" == R4 ]]; then
            case "${r4_action}" in
                help|--help|-h)
                    echo "Shared hardware: bash sim.sh R4 hw help"
                    echo "Support/HOME/status/hold/stop and service commands: bash sim.sh R4 hw ACTION"
                    echo "Select gait: bash sim.sh R4_1 hw run [--steps N] or bash sim.sh R4_2 hw run [--cycles 2|4|8]"
                    echo "R4_2 backward: bash sim.sh R4_2 hw back [--cycles 2|4|8]; separate command, no automatic chaining."
                    echo "R4_2 turn: bash sim.sh R4_2 hw left|right [--cycles 1|2|4|8]. W/S/A/D command aliases: w/s/a/d."
                    echo "R4_2-1 anti-fold C: bash sim.sh R4_2-1 hw run [--cycles 1..12]; separate 8s profile under R4_2/R4_2-1."
                    echo "Simulation: bash sim.sh R4_1|R4_2 build|model|static|gait|test|view|export [options]"
                    exit 0 ;;
                *) echo "R4 is the shared hardware entry: bash sim.sh R4 hw help. Select R4_1 or R4_2 for simulation." >&2; exit 2 ;;
            esac
        fi
        case "${r4_action}" in
            help|--help|-h)
                echo "${r4_version} simulation only: bash sim.sh ${r4_version} build|model|static|gait|test|view|export [options]"
                echo "hardware: bash sim.sh ${r4_version} hw help (four-channel/16-axis executor)"
                echo "Shared model: embedded_sim/r4/models; gait: embedded_sim/r4/${r4_version}."
                if [[ "${r4_version}" == R4_1 ]]; then
                    echo "gait/view default: 4 sequential leg swings = one FL/RR/FR/RL round."
                else
                    echo "R4_2 uploaded J1-40deg / J3=-0.90*J1 / J4-HOME-held profile; --cycles 2|4|8 counts full 7s cycles."
                    echo "gait/export/view default: 8 cycles plus 3s HOME reference. view is kinematic reference preview on the shared XML."
                    echo "Hardware only: hw run/back/left/right select separate finite actions; w/s/a/d are command aliases. Turn angle is not measured."
                fi
                echo "view: Space pause, Esc close; --continuous repeats until closed."
                echo "Logs: logs/sim/${r4_version}. Build: build/${r4_version}."
                echo "Simulation actions do not operate motors. Hardware requires the explicit ${r4_version} hw entry."
                exit 0 ;;
            build|model|static|gait|test|view|export) ;;
            *) echo "This action path is simulation only; use ${r4_version} hw for hardware. Unsupported action: ${r4_action}. Use view/gait, not hardware commands." >&2; exit 2 ;;
        esac
        require_component "embedded_sim/r4/CMakeLists.txt" "${r4_version}"
        r4_source="${IM6014_DIR}/embedded_sim/r4"
        r4_build="${IM6014_DIR}/build/${r4_version}"
        if [[ -f "${r4_build}/CMakeCache.txt" ]]; then
            r4_cache_source="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "${r4_build}/CMakeCache.txt")"
            r4_cache_build="$(sed -n 's/^CMAKE_CACHEFILE_DIR:INTERNAL=//p' "${r4_build}/CMakeCache.txt")"
            if [[ "${r4_cache_source}" != "${r4_source}" || "${r4_cache_build}" != "${r4_build}" ]]; then
                # Whole-folder uploads may include workstation CMake caches.
                # Preserve this release's old build, then configure locally.
                # Refuse linked build paths so the move stays in this checkout.
                if [[ -L "${IM6014_DIR}/build" || -L "${r4_build}" ]]; then
                    echo "Cannot archive a linked R4 build path: ${r4_build}" >&2
                    exit 2
                fi
                r4_cache_backup="${r4_build}.uploaded_$(date +%Y%m%d_%H%M%S)_$$"
                if [[ -e "${r4_cache_backup}" || -L "${r4_cache_backup}" ]]; then
                    echo "R4 build backup already exists: ${r4_cache_backup}" >&2
                    exit 2
                fi
                mv -- "${r4_build}" "${r4_cache_backup}"
                echo "检测到其他目录的编译缓存，已备份到 ${r4_cache_backup}；正在本机重新编译。"
            fi
        fi
        echo "Simulation version: ${r4_version}"
        echo "Simulation source: ${r4_source}/${r4_version}"
        echo "Shared model: ${r4_source}/models/climb_robot_r4_torque20.xml"
        cmake -S "${r4_source}" -B "${r4_build}" -DCMAKE_BUILD_TYPE=Release \
            -DBUILD_TESTING=ON -DIM6014_R4_VERSION="${r4_version}"
        cmake --build "${r4_build}" -j"${JOBS}"
        case "${r4_action}" in
            build) exit 0 ;;
            test) exec ctest --test-dir "${r4_build}" --output-on-failure -R "^${r4_prefix}_" "$@" ;;
        esac
        if [[ "${r4_version}" == R4_2 ]]; then
            exec python3 "${r4_source}/R4_2/run.py" "${r4_action}" --build-dir "${r4_build}" "$@"
        fi
        r4_args=()
        case "${r4_action}" in
            model) r4_args=(--check-model) ;;
            static) r4_args=(--check-static) ;;
            gait) r4_args=(--check-gait) ;;
            export)
                r4_args=(--check-gait)
                r4_has_trajectory=false
                for r4_argument in "$@"; do [[ "${r4_argument}" != --hardware-trajectory ]] || r4_has_trajectory=true; done
                if [[ "${r4_has_trajectory}" == false ]]; then
                    r4_args+=(--hardware-trajectory "${IM6014_DIR}/trajectories/R4_1/gait.csv")
                fi ;;
        esac
        if [[ "${r4_action}" == gait || "${r4_action}" == view || "${r4_action}" == export ]]; then
            r4_has_log=false
            for r4_argument in "$@"; do [[ "${r4_argument}" != --log ]] || r4_has_log=true; done
            if [[ "${r4_has_log}" == false ]]; then
                mkdir -p -- "${IM6014_DIR}/logs/sim/${r4_version}"
                r4_log="${IM6014_DIR}/logs/sim/${r4_version}/$(date +%Y%m%d_%H%M%S)_$$.csv"
                r4_args+=(--log "${r4_log}")
                echo "Simulation log: ${r4_log}"
            fi
        fi
        exec "${r4_build}/r4_1_sim" "${r4_args[@]}" "$@" ;;
esac
case "${action}" in
    help|--help|-h)
        echo "control_r4: standalone four-legged project, R4_1, R4_2 and nested R4_2-1."
        echo "Simulation: bash sim.sh R4_1|R4_2 build|model|static|gait|test|view|export [options]"
        echo "Shared hardware: bash sim.sh R4 hw help"
        echo "Manual suction: bash sim.sh suction help (sensor IDs 4/8/12/16; independent of motors)"
        echo "R5_1 combined control: bash sim.sh combined check|manual-start|manual|status|watch|stop"
        echo "R5 free combined: bash sim.sh combined-free check-baseline|prepare|prepare-v3|check|manual-start|manual|status|stop"
        echo "R5 independent V3/V2: bash sim.sh motor-only prepare-cycles|check-cycles|prepare|check|start|status|hold (W/S --cycles 1/2/4)"
        echo "R5 one-cycle supported demo: bash sim.sh turn30-v2 --help"
        echo "R5 supported 30-degree turn: bash sim.sh turn30-v2 check|status|watch|start|next|hold (see README.md)"
        echo "R5 diagonal combined: bash sim.sh combined-biped check|manual-start|manual|status|watch|stop|cancel|suction-status"
        echo "R5 browser monitor/control: bash sim.sh monitor [--port 8765]; board-only checks: monitor test"
        echo "Gait execution: bash sim.sh R4_1|R4_2|R4_2-1 hw run [options]"
        echo "R5 model: bash sim.sh R5 model; straight: R5_2 hw help; WSAD: R5_2-1 hw help. R5_1 single-leg: hw run --steps N; all profiles share measured R5 calibration."
        echo "Free first-leg simulation only: bash sim.sh R5_1 online-build|online-test|online|online-check|online-info; separate build/R5_free."
        ;;
    *)
        echo "Use bash sim.sh R4 hw help, or select R4_1/R4_2 for gait execution and simulation." >&2
        exit 2
        ;;
esac
