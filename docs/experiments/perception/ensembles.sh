#!/usr/bin/env bash
# The perception phase's ensembles on the MuJoCo plant (docs/superpowers/plans/2026-12-01-perception.md). A rerun skips
# finished runs. Never overlap with Unity Play or another timed ensemble (fanless host); power, lid open.
#
#   caffeinate -i bash docs/experiments/perception/ensembles.sh given base_given
#   caffeinate -i bash docs/experiments/perception/ensembles.sh perceived p1
#   caffeinate -i bash docs/experiments/perception/ensembles.sh perceived p_stop --stop-check
#
# F2, realistic, seeds 1-20 (SEEDS=n overrides), --prediction --seed-detail --diagnostics, into
# experiment_runs/perception/<NAME>/<set> (a changed setting goes to a NEW name). SETS picks the sets (default: statics,
# beams, gaps, door, workers; stress and maperror are named):
#   statics   unknown static obstacles on lattice routes: the two low beams, door then beam, the right-swing gate, the
#             pallet, 100 runs
#   beams     E3's eight beam cells (the beam unknown), their own scenario routes, 160 runs
#   gaps      E3's eight gap cells (braces known: the phantom check), their own scenario routes, 160 runs
#   door      corpus_door.json (R4's goal after a stop in the hallway), lattice routes, 60 runs (nothing unknown)
#   workers   the three worker cells, lattice routes, 60 runs
#   stress    v2_worker_cuts_in_nav with movers that do not yield (--movers-no-yield), lattice routes, 20 runs (Task 9)
#   maperror  the gap cells with brace_left moved 1, 3, 5, 8, 12 cm into the gap in the plant only, 40 cells
# given: the planners get every scenario obstacle and mover as ground truth (today's behaviour); no lidar (Task 0: the
# lidar changes no frame but the Scan frames, and a run's log grows from under 1 MB to about 44 MB with it).
# perceived: --perception perceived --lidar, the Scan frames decimated to every 100th (--scan-decimation 100: the
# perception consumes every scan; the log keeps one in ten seconds). Further options (--stop-check, --medium-config F,
# --b5-config F with --tag T) go to every run.
set -euo pipefail
cd "$(dirname "$0")/../../.."
condition="${1:?condition: given | perceived}"
name="${2:?NAME (the output directory under experiment_runs/perception)}"
shift 2
[[ "${condition}" == given || "${condition}" == perceived ]] || { echo "condition: given | perceived" >&2; exit 2; }
[[ "${name}" =~ ^[A-Za-z0-9_]+$ ]] || { echo "NAME is letters, digits and _" >&2; exit 2; }
extra=("$@")
jobs="${JOBS:-$(sysctl -n hw.perflevel0.physicalcpu 2>/dev/null || nproc)}"
seeds="${SEEDS:-20}"
sets="${SETS:-statics,beams,gaps,door,workers}"
for s in ${sets//,/ }; do
  case "${s}" in statics|beams|gaps|door|workers|stress|maperror) ;; *) echo "SETS: unknown set ${s}" >&2; exit 2 ;; esac
done
campaign=(python3 tools/plant/plant_campaign.py run)
supports() { "${campaign[@]}" --help | grep -q -- "$1"; }
condition_args=()
if [[ "${condition}" == perceived ]]; then
  supports --perception || { echo "this build's plant_campaign.py has no --perception (plan Task 1)" >&2; exit 2; }
  condition_args=(--perception perceived --lidar --scan-decimation 100)
fi
if [[ ",${sets}," == *",maperror,"* ]]; then
  supports --perception || { echo "the maperror set needs the corpus field map_error (plan Task 1)" >&2; exit 2; }
fi
root="experiment_runs/perception/${name}"
corpus=docs/experiments/perception/corpus_perception.json
common=(--mode realistic --kinds f2 --seeds "${seeds}" --jobs "${jobs}" --prediction --seed-detail --diagnostics
        ${condition_args[@]+"${condition_args[@]}"} ${extra[@]+"${extra[@]}"})
cells_of() {  # the corpus cells of a set, comma-separated
  python3 -c "import json,sys; print(','.join(c['cell'] for c in json.load(open('${corpus}'))['cells'] if c.get('set') == sys.argv[1]))" "$1"
}
run_set() {  # SET [--routes lattice]
  local set_name="$1"; shift
  echo "== ${name} (${condition}): ${set_name} =="
  "${campaign[@]}" --corpus "${corpus}" --cells "$(cells_of "${set_name}")" "$@" "${common[@]}" --out "${root}/${set_name}"
}
for s in ${sets//,/ }; do
  case "${s}" in
    statics|workers) run_set "${s}" --routes lattice ;;
    stress) run_set "${s}" --routes lattice --movers-no-yield ;;
    beams|gaps|maperror) run_set "${s}" ;;
    door)
      echo "== ${name} (${condition}): door =="
      "${campaign[@]}" --corpus docs/experiments/medium-diagnosis/corpus_door.json --routes lattice "${common[@]}" \
        --out "${root}/door" ;;
  esac
done
