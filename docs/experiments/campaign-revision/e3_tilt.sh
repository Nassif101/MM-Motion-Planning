#!/usr/bin/env bash
# E3's fixed-margin sweep on the tilted cells (campaign revision plan Task 10, design 5.4), from
# docs/experiments/execution-fixes/e3_ensembles.sh: the same margins, tags, row traces and options, on the tilted
# corpus. A rerun skips finished runs. Never overlap with Unity Play or another timed ensemble (fanless host); power,
# lid open.
#
#   caffeinate -i bash docs/experiments/campaign-revision/e3_tilt.sh sweep realistic|ideal
#   caffeinate -i bash docs/experiments/campaign-revision/e3_tilt.sh control
#
# sweep  the tilted cells (corpus_tilt.json): arm and panel margin 0.05, 0.04, 0.03, 0.02 m in B5 and the medium
#        planner alike, F2 with the tilt seeds, seeds 1-20 (SEEDS=n overrides), into
#        experiment_runs/campaign-revision/e3_tilt/sweep (OUT=dir overrides: a rerun after a changed cell or config
#        goes to a NEW directory, never into an old one). As in E3: the given condition, no lidar, no stop check.
#        realistic  tags m050 m040 m030 m020; the row trace on m050 and m030; the plant runs' default tracking model
#        ideal      the plant executing the commands as sent, B5 with the unicycle (--tracking-model none); tags i050
#                   i040 i030 i020; the row trace on i050 (the check that the tracking error is near zero there)
# control  two of E3's own cells (its first beam and gap steps, straight) on today's stack and the installed configs
#          (margin 0.05 m), realistic, row trace, seeds 1-20, into experiment_runs/campaign-revision/e3_tilt/control
#          (OUT=dir overrides). E3's numbers date from 2026-11-18, before 5B, 5C and the tilt seeds: a difference
#          between them and the tilted cells is the tilt's only against these runs.
# The configs are today's with the one value changed (configs/; E3's own copies date from before 5B, 5C and the tilt
# seeds): tools/plant/test_e3_tilt.py holds them to the adopted files.
set -euo pipefail
cd "$(dirname "$0")/../../.."

stage="${1:?stage: sweep | control}"
jobs="${JOBS:-$(sysctl -n hw.perflevel0.physicalcpu 2>/dev/null || nproc)}"
seeds="${SEEDS:-20}"
configs=docs/experiments/campaign-revision/configs
corpus=docs/experiments/campaign-revision/corpus_tilt.json
container="${CONTAINER:-mm-motion-planning-ma-robot-sim-1}"
binary=/workspaces/mm-motion-planning/ros2_ws/install/mobile_manipulator_campaign/lib/mobile_manipulator_campaign/plant_campaign

# The commit, the tree's state and the installed binary a leg ran on, into DIR/provenance.txt before and after its
# runs: nothing else pins the binary under a sweep (build nothing while one runs).
provenance() {
  mkdir -p "$1"
  { echo "== $2 $(date -u +%Y-%m-%dT%H:%M:%SZ)"; git rev-parse HEAD; git status --porcelain
    docker exec "${container}" sha256sum "${binary}"; } >> "$1/provenance.txt"
}

case "${stage}" in
  sweep)
    leg="${2:?leg: realistic | ideal}"
    case "${leg}" in realistic | ideal) ;; *) echo "leg: realistic | ideal" >&2; exit 2 ;; esac
    out="${OUT:-experiment_runs/campaign-revision/e3_tilt/sweep}"
    provenance "${out}" "sweep ${leg}: before"
    for mm in 050 040 030 020; do
      args=(--corpus "${corpus}" --seeds "${seeds}" --jobs "${jobs}" --kinds f2 --out "${out}")
      # the installed configs are the 0.05 m margin; the others are their copies with the one value changed
      if [ "${mm}" != 050 ]; then
        args+=(--b5-config "${configs}/b5_margin_${mm}.yaml" --medium-config "${configs}/medium_margin_${mm}.yaml")
      fi
      case "${leg}" in
        realistic)
          args+=(--mode realistic --tag "m${mm}")
          if [ "${mm}" = 050 ] || [ "${mm}" = 030 ]; then args+=(--row-trace); fi ;;
        ideal)
          args+=(--mode ideal --tracking-model none --tag "i${mm}")
          if [ "${mm}" = 050 ]; then args+=(--row-trace); fi ;;
      esac
      echo "== sweep ${leg} margin 0.${mm} m =="
      python3 tools/plant/plant_campaign.py run --container "${container}" "${args[@]}"
    done
    provenance "${out}" "sweep ${leg}: after" ;;
  control)
    out="${OUT:-experiment_runs/campaign-revision/e3_tilt/control}"
    provenance "${out}" "control: before"
    python3 tools/plant/plant_campaign.py run --container "${container}" \
      --corpus docs/experiments/execution-fixes/corpus_e3_tight.json \
      --cells e3_beam_straight_1,e3_gap_straight_1 --seeds "${seeds}" --jobs "${jobs}" --kinds f2 \
      --mode realistic --tag m050 --row-trace --out "${out}"
    provenance "${out}" "control: after" ;;
  *) echo "stage: sweep | control" >&2; exit 2 ;;
esac
