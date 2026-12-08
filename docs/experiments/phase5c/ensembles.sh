#!/usr/bin/env bash
# Phase 5C's ensembles on the MuJoCo plant (docs/superpowers/plans/2026-12-07-phase5c-workers.md), a copy of the
# perception phase's runner. A rerun skips finished runs. Never overlap with Unity Play or another timed ensemble
# (fanless host); power, lid open.
#
#   caffeinate -i bash docs/experiments/phase5c/ensembles.sh given b_given
#   caffeinate -i bash docs/experiments/phase5c/ensembles.sh perceived c1_perc --worker-policy
#   caffeinate -i bash docs/experiments/phase5c/ensembles.sh given final_off_given --no-worker-policy
# (the worker policy is the shipped default since the closing runs: no flag = on; the sets before them ran with the
# default off and named --worker-policy)
#
# F2, realistic, lattice routes, seeds 1-20 (SEEDS=n overrides), the stop check, --prediction --seed-detail
# --diagnostics, into experiment_runs/phase5c/<NAME>/<set> (a changed setting goes to a NEW name). SETS picks the sets
# (default workers,cutin,indoor), cells from corpus_phase5c.json:
#   workers   perception's three worker cells (crossing, late crossing, stops in lane), 60 runs
#   cutin     v2_worker_cuts_in_nav, the worker yields, 20 runs
#   stress    v2_worker_cuts_in_nav with movers that do not yield (--movers-no-yield), 20 runs
#   walkin    v2_worker_walks_in_nav with movers that do not yield, 20 runs
#   indoor    the three hallway cells (the worker leaves; stays; stays clear of R4's door: the long way), 60 runs
#   detour    the third of them alone (its policy-off baseline), 20 runs
#   controls  perception's statics cells (100 runs) and corpus_door.json (60 runs): no worker
# given: the planners get every scenario obstacle and mover as ground truth; no lidar. perceived: --perception
# perceived --lidar --scan-decimation 100. Further options (--worker-policy, --no-worker-policy, --medium-config F) go to every run.
set -euo pipefail
cd "$(dirname "$0")/../../.."
condition="${1:?condition: given | perceived}"
name="${2:?NAME (the output directory under experiment_runs/phase5c)}"
shift 2
[[ "${condition}" == given || "${condition}" == perceived ]] || { echo "condition: given | perceived" >&2; exit 2; }
[[ "${name}" =~ ^[A-Za-z0-9_]+$ ]] || { echo "NAME is letters, digits and _" >&2; exit 2; }
extra=("$@")
jobs="${JOBS:-$(sysctl -n hw.perflevel0.physicalcpu 2>/dev/null || nproc)}"
seeds="${SEEDS:-20}"
sets="${SETS:-workers,cutin,indoor}"
for s in ${sets//,/ }; do
  case "${s}" in workers|cutin|stress|walkin|indoor|detour|controls) ;; *) echo "SETS: unknown set ${s}" >&2; exit 2 ;; esac
done
campaign=(python3 tools/plant/plant_campaign.py run)
condition_args=()
if [[ "${condition}" == perceived ]]; then
  condition_args=(--perception perceived --lidar --scan-decimation 100)
fi
root="experiment_runs/phase5c/${name}"
corpus=docs/experiments/phase5c/corpus_phase5c.json
common=(--mode realistic --kinds f2 --seeds "${seeds}" --jobs "${jobs}" --routes lattice --stop-check --prediction
        --seed-detail --diagnostics ${condition_args[@]+"${condition_args[@]}"} ${extra[@]+"${extra[@]}"})
cells_of() {  # the corpus cells of a set, comma-separated
  python3 -c "import json,sys; print(','.join(c['cell'] for c in json.load(open('${corpus}'))['cells'] if sys.argv[1] in c['sets']))" "$1"
}
run_set() {  # SET [plant_campaign options]
  local set_name="$1"; shift
  echo "== ${name} (${condition}): ${set_name} =="
  "${campaign[@]}" --corpus "${corpus}" --cells "$(cells_of "${set_name}")" "$@" "${common[@]}" --out "${root}/${set_name}"
}
for s in ${sets//,/ }; do
  case "${s}" in
    workers|cutin|indoor|detour) run_set "${s}" ;;
    stress|walkin) run_set "${s}" --movers-no-yield ;;
    controls)
      run_set controls
      echo "== ${name} (${condition}): door =="
      "${campaign[@]}" --corpus docs/experiments/medium-diagnosis/corpus_door.json "${common[@]}" --out "${root}/door" ;;
  esac
done
