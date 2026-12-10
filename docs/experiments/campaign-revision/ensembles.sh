#!/usr/bin/env bash
# The campaign revision's ensembles on the MuJoCo plant (docs/superpowers/plans/2026-12-09-campaign-revision.md,
# Task 6), in the style of phase5c/ensembles.sh. A rerun skips finished runs. Never overlap with Unity Play or another
# timed ensemble (fanless host); power, lid open.
#
#   caffeinate -i bash docs/experiments/campaign-revision/ensembles.sh NAME
#   SETS=f2 SEEDS=1 bash docs/experiments/campaign-revision/ensembles.sh smoke
#
# The tilted cells of corpus_tilt.json (CELLS=a,b picks some), each on its scenario's own route, in the ensemble
# condition: realistic, perceived (--perception perceived --lidar --scan-decimation 100), the stop check,
# --prediction --seed-detail --diagnostics, seeds 1-20 (SEEDS=n overrides), into
# experiment_runs/campaign-revision/<NAME>/<set> (a changed setting goes to a NEW name). SETS picks the sets (default
# f2,j4,b5), 20 runs per cell each:
#   f2  the hierarchy with the shipped medium planner (six arm joints)
#   j4  the hierarchy with the four-joint mask (medium_4joint.yaml: the pan, the lift, the elbow, wrist_2); the run
#       names carry -j4
#   b5  B5 alone on the route
# Further options (--medium-config F, --b5-config F --tag T) go to every run of every set; a --medium-config or a
# --tag of the caller's beside the j4 set is refused (the set has its own).
set -euo pipefail
cd "$(dirname "$0")/../../.."
name="${1:?NAME (the output directory under experiment_runs/campaign-revision)}"
shift
[[ "${name}" =~ ^[A-Za-z0-9_]+$ ]] || { echo "NAME is letters, digits and _" >&2; exit 2; }
extra=("$@")
jobs="${JOBS:-$(sysctl -n hw.perflevel0.physicalcpu 2>/dev/null || nproc)}"
seeds="${SEEDS:-20}"
sets="${SETS:-f2,j4,b5}"
for s in ${sets//,/ }; do
  case "${s}" in
    f2|b5) ;;
    j4)
      for option in ${extra[@]+"${extra[@]}"}; do
        case "${option}" in
          --medium-config|--medium-config=*|--tag|--tag=*)
            echo "the j4 set has its own --medium-config and --tag: run it without ${option%%=*}" >&2; exit 2 ;;
        esac
      done ;;
    *) echo "SETS: unknown set ${s}" >&2; exit 2 ;;
  esac
done
campaign=(python3 tools/plant/plant_campaign.py run)
root="experiment_runs/campaign-revision/${name}"
cells=()
if [[ -n "${CELLS:-}" ]]; then
  cells=(--cells "${CELLS}")
fi
common=(--corpus docs/experiments/campaign-revision/corpus_tilt.json ${cells[@]+"${cells[@]}"} --mode realistic
        --seeds "${seeds}" --jobs "${jobs}" --stop-check --prediction --seed-detail --diagnostics
        --perception perceived --lidar --scan-decimation 100 ${extra[@]+"${extra[@]}"})
run_set() {  # SET [plant_campaign options]
  local set_name="$1"; shift
  echo "== ${name}: ${set_name} =="
  "${campaign[@]}" "$@" "${common[@]}" --out "${root}/${set_name}"
}
for s in ${sets//,/ }; do
  case "${s}" in
    f2) run_set f2 --kinds f2 ;;
    j4) run_set j4 --kinds f2 --medium-config ros2_ws/src/mobile_manipulator_medium/config/medium_4joint.yaml --tag j4 ;;
    b5) run_set b5 --kinds b5 ;;
  esac
done
