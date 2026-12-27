#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$0")/../.." && pwd)"
build="$root/build/sim"
seed="${SEED:-1}"
status=0
pids=()

run_tb() {
    local tb="$1" count="$2"
    shift 2
    local dir="$build/$tb${VARIANT:-}"
    rm -rf "$dir"
    mkdir -p "$dir"
    if [ -n "${FILTER:-}" ]; then
        python3 "$root/model/gen_filter_vectors.py" --count "$count" --seed "$seed" \
            --captures "$root"/data/radar/*.bin --out "$dir"
    elif [ -n "${FUSION:-}" ]; then
        python3 "$root/model/gen_fusion_vectors.py" --kind "$FUSION" --count "$count" --seed "$seed" --out "$dir"
    elif [ -n "${CAPTURE:-}" ]; then
        python3 "$root/model/gen_radar_vectors.py" --capture "$CAPTURE" --out "$dir"
    elif [ "$count" -gt 0 ]; then
        python3 "$root/model/gen_radar_vectors.py" --count "$count" --seed "$seed" --out "$dir"
    fi
    (
        cd "$dir"
        elab=(${ELAB_ARGS:-})
        if [ -n "${SELFTEST:-}" ]; then
            read -r events frames errs < selftest_params.txt
            elab+=(-generic_top "NUM_EVENTS=$events" -generic_top "NUM_FRAMES=$frames" -generic_top "NUM_ERRORS=$errs")
        fi
        xvlog -sv "$@" "$root/hw/tb/$tb.sv" > compile.log 2>&1 &&
        xelab "$tb" "${elab[@]}" -s sim > elab.log 2>&1 &&
        xsim sim -R -sv_seed "$seed" > run.log 2>&1
    ) || true
    if grep -q "^PASS $tb" "$dir/run.log" 2>/dev/null; then
        grep "^PASS" "$dir/run.log"
    else
        echo "FAIL $tb${VARIANT:-} (see $dir)"
        grep -hE "ERROR|FAIL|Fatal" "$dir"/*.log | head -20 || true
        return 1
    fi
}

rtl="$root/hw/rtl"
chk="$root/hw/tb/radar_checker.sv"

run_tb tb_uart_rx 0 "$rtl/uart_rx.v" & pids+=($!)
run_tb tb_radar_parser 5000 "$rtl/radar_parser.v" "$chk" & pids+=($!)
run_tb tb_radar_frontend 200 "$rtl/uart_rx.v" "$rtl/radar_parser.v" "$rtl/radar_frontend.v" "$chk" & pids+=($!)

ctrl=("$rtl/traffic_state_machine.v" "$rtl/safety_interlock.v" "$rtl/traffic_controller.v")
run_tb tb_safety_interlock 0 "$rtl/safety_interlock.v" & pids+=($!)
run_tb tb_traffic_controller 0 "${ctrl[@]}" & pids+=($!)
VARIANT=_real_time ELAB_ARGS="-generic_top SCALE=1 -generic_top CYCLES=20" \
    run_tb tb_traffic_controller 0 "${ctrl[@]}" & pids+=($!)

SELFTEST=1 run_tb tb_selftest 60 "$rtl"/*.v "$root/hw/board/uart_tx.v" \
    "$root/hw/board/radar_selftest.v" "$root/hw/board/traffic_selftest.v" & pids+=($!)

VARIANT=_recorded CAPTURE="$root/data/radar/ld2450_desk.bin" \
    run_tb tb_radar_frontend 0 "$rtl/uart_rx.v" "$rtl/radar_parser.v" "$rtl/radar_frontend.v" "$chk" & pids+=($!)

FILTER=1 run_tb tb_radar_target_filter 20000 "$rtl/radar_target_filter.v" & pids+=($!)

FUSION=zone run_tb tb_pedestrian_zone_detector 20000 "$rtl/pedestrian_zone_detector.v" & pids+=($!)
FUSION=fusion run_tb tb_sensor_fusion 20000 "$rtl/sensor_fusion.v" & pids+=($!)

run_tb tb_vehicle_demand 0 "$rtl/vehicle_density_estimator.v" "$rtl/adaptive_timer.v" & pids+=($!)
run_tb tb_system_monitor 0 "$rtl/system_monitor.v" & pids+=($!)

run_tb tb_nightcross_core 0 "$rtl"/*.v & pids+=($!)

run_tb tb_nightcross_axi 0 "$rtl"/*.v "$root/hw/board/uart_tx.v" "$root/hw/kv260/nightcross_axi.v" & pids+=($!)

for pid in "${pids[@]}"; do
    wait "$pid" || status=1
done

exit "$status"
