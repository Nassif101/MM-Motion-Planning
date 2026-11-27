#!/usr/bin/env bash
# Phase 5B fixes' ensembles on the MuJoCo plant (docs/superpowers/plans/2026-11-25-phase5b-fixes.md). A rerun skips
# finished runs. Never overlap with Unity Play or another timed ensemble (fanless host); power, lid open.
#
#   caffeinate -i bash docs/experiments/phase5b/ensembles.sh baseline base_8a12cd2
#   caffeinate -i bash docs/experiments/phase5b/ensembles.sh variant s1_time --b5-config docs/experiments/phase5b/b5_time.yaml
#
# Three sets, F2, realistic, seeds 1-20 (SEEDS=n overrides), --prediction --seed-detail, into
# experiment_runs/phase5b/<NAME>/{gap,door,beam} (a changed setting goes to a NEW name):
#   gap   E3's eight gap cells (corpus_e3_tight.json, their own scenario routes, tag m050), 160 runs
#   door  corpus_door.json (R4's goal after a stop in the hallway: C1's mouth, west, east), lattice routes, 60 runs
#   beam  the 1.23 m low beam (corpus_diag.json, v2_low_beam_123_nav), lattice routes, 20 runs
# variant passes --b5-config FILE, --medium-config FILE (repository-relative) and/or --iteration-budget N (F2's
# iterations per cycle, default 30) to every run, tagged with NAME
# (plant_campaign needs a tag for a variant; the gap runs keep m050 in front: m050_NAME). SETS=gap,door,beam picks the
# sets.
set -euo pipefail
cd "$(dirname "$0")/../../.."
mode="${1:?mode: baseline | variant}"
name="${2:?NAME (the output directory under experiment_runs/phase5b)}"
shift 2
extra=()
if [[ "${mode}" == "variant" ]]; then
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --b5-config|--medium-config|--iteration-budget) extra+=("$1" "$2"); shift 2 ;;
      *) echo "unknown option $1" >&2; exit 2 ;;
    esac
  done
  [[ ${#extra[@]} -gt 0 ]] || { echo "variant needs --b5-config, --medium-config and/or --iteration-budget" >&2; exit 2; }
elif [[ "${mode}" != "baseline" || $# -gt 0 ]]; then
  echo "usage: ensembles.sh baseline NAME | variant NAME [--b5-config F] [--medium-config F] [--iteration-budget N]" >&2; exit 2
fi
gap_tag=(--tag m050)
var_tag=()
if [[ "${mode}" == "variant" ]]; then
  [[ "${name}" =~ ^[A-Za-z0-9_]+$ ]] || { echo "a variant NAME is letters, digits and _ (it is the runs' tag)" >&2; exit 2; }
  gap_tag=(--tag "m050_${name}")
  var_tag=(--tag "${name}")
fi
jobs="${JOBS:-$(sysctl -n hw.perflevel0.physicalcpu 2>/dev/null || nproc)}"
seeds="${SEEDS:-20}"
sets="${SETS:-gap,door,beam}"
for s in ${sets//,/ }; do
  [[ "${s}" == gap || "${s}" == door || "${s}" == beam ]] || { echo "SETS: unknown set ${s} (gap, door, beam)" >&2; exit 2; }
done
root="experiment_runs/phase5b/${name}"
common=(--mode realistic --kinds f2 --seeds "${seeds}" --jobs "${jobs}" --prediction --seed-detail ${extra[@]+"${extra[@]}"})
diag=docs/experiments/medium-diagnosis
if [[ ",${sets}," == *",gap,"* ]]; then
  echo "== ${name}: E3's gap cells =="
  python3 tools/plant/plant_campaign.py run --corpus docs/experiments/execution-fixes/corpus_e3_tight.json \
    --cells e3_gap_straight_1,e3_gap_straight_2,e3_gap_straight_3,e3_gap_straight_4,e3_gap_turn_1,e3_gap_turn_2,e3_gap_turn_3,e3_gap_turn_4 \
    "${gap_tag[@]}" "${common[@]}" --out "${root}/gap"
fi
if [[ ",${sets}," == *",door,"* ]]; then
  echo "== ${name}: R4's door from the hallway =="
  python3 tools/plant/plant_campaign.py run --corpus "${diag}/corpus_door.json" --routes lattice ${var_tag[@]+"${var_tag[@]}"} \
    "${common[@]}" --out "${root}/door"
fi
if [[ ",${sets}," == *",beam,"* ]]; then
  echo "== ${name}: the low beam =="
  python3 tools/plant/plant_campaign.py run --corpus "${diag}/corpus_diag.json" --cells v2_low_beam_123_nav \
    --routes lattice ${var_tag[@]+"${var_tag[@]}"} "${common[@]}" --out "${root}/beam"
fi
