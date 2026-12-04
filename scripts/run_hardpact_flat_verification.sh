#!/usr/bin/env bash
# Offline orchestration only: every controller/physics update runs in the native
# C++ executable. Cases are sequential so they do not compete for timing samples.
set -euo pipefail
cd "$(dirname "$0")/.."
output="${1:-docs/validation/extended_2026_12_03}"
mkdir -p "$output"
export MUJOCO_PLUGIN_DIR="${MUJOCO_PLUGIN_DIR:-/usr/local/bin/mujoco_plugin}"
executable=./build/hardpact/hardpact_mujoco_test
scene=../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml
liquid=params/hardpact_liquid_config.yaml
original=params/hardpact_config.yaml
printf 'case\texit_code\n' > "$output/status.tsv"
printf '#!/usr/bin/env bash\n' > "$output/commands.sh"
overall=0
run_case() {
    local name="$1" config="$2"; shift 2
    local args=("$executable" "$config" "$scene" "$@" --csv "$output/$name")
    printf '%q ' "${args[@]}" >> "$output/commands.sh"
    printf '\n' >> "$output/commands.sh"
    printf 'Running %s\n' "$name"
    local result=0
    "${args[@]}" > "$output/$name.txt" 2>&1 || result=$?
    printf '%s\t%s\n' "$name" "$result" >> "$output/status.tsv"
    # Keep the original failed logs/telemetry. Never retry, loosen the deadline,
    # or restart policy automatically to turn an incomplete trial into a pass.
    if [ "$result" -ne 0 ]; then overall=1; fi
    rg '^mujoco |^FAIL ' "$output/$name.txt" || true
}
run_case liquid_stand "$liquid" 60 0 1 0
run_case liquid_forward "$liquid" 60 0.8 1 0
run_case liquid_slow "$liquid" 30 0.3 1 0
run_case liquid_reverse "$liquid" 30 -0.6 1 0
run_case liquid_lateral "$liquid" 30 0 1 0 --command 0 0.35 0
run_case liquid_turn "$liquid" 30 0 1 0 --command 0 0 0.7
run_case liquid_random_42 "$liquid" 60 0 1 0 --random 42 --hold 4
run_case liquid_random_104729 "$liquid" 60 0 1 0 --random 104729 --hold 4
run_case liquid_random_20261203 "$liquid" 60 0 1 0 --random 20261203 --hold 4
run_case liquid_random_moderate "$liquid" 60 0 1 0 --random 42 --hold 4 --range 0.6 0.3 0.6
run_case liquid_random_qp_off "$liquid" 60 0 0 0 --random 104729 --hold 4
run_case original_random "$original" 60 0 1 0 --random 104729 --hold 4
exit "$overall"
