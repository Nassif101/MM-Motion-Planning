# Whole-route posture profile: design

Status: approved by the user 2026-11-29 (brainstormed 2026-11-29; builder check done). Code starts after Phase 5B is merged.

## Intent

The arm should start large reconfigurations early and carry them out smoothly, because they were planned with the whole
approach in view. Today no layer plans the arm beyond F2's 8 s horizon (about 2.4 m at 0.3 m/s):

- The router plans the base path only, in 2D.
- F2 plans base and arm together, but only what its horizon contains.
- B5 tracks F2 over 2 s.

F2 therefore learns of a door when it is already close. Phase 5B worked around that with pose seeds and passage rules.
The measurements behind this design (docs/experiments/phase5b/results.md, Tasks 12-14):

- F2 finds a passing plan about 2.8 m before a door and loses it the next cycle. It commits at about 0.55 m.
- The posture choice is remade every cycle from near-ties. Each fix in 5B was a rule on that choice.
- Without the pose seeds the current structure fails: R4 1/60, hallway first goal 31/60 (`noseeds2`, the clearance
  term keeping its push).
- The seeds take about two thirds of F2's cycle time (median 66 ms with them, 22 ms without).

This design adds the missing long view as a layer of its own and removes the per-cycle choice.

## Goals

- A posture profile `q(s)`: the six arm joints as a smooth function of arc length along the whole route, computed when a
  route is accepted.
- F2 follows the profile with one warm-started solve per cycle. Its pose seeds are off; a switch turns them back on.
- A three-way comparison on the 5B run sets (door, gap, beam): the checkpoint-3 defaults, the best 5B setting, and
  the profile with seeds off.

## Non-goals

- Changing the base path. The router stays 2D and unaware of the arm.
- Reverse motion (deferred by the user, 2026-11-29).
- Goals behind the 0.90 m core doors (not fixed; the user avoids them).
- Plant-run qualification of new poses (later, if static screening proves too weak).
- Lidar-perceived obstacles. The interfaces must allow them; the perception phase delivers them.

## Anti-goals

- The robot visibly snapping between named poses. Candidate poses are scaffolding for the search only.
- A profile that keeps changing while nothing in the world or the route changed.
- A layer that makes a route update slower than F2's cycle can absorb.

## Approaches

Three ways to give the stack the long view were considered (user, 2026-11-29):

1. **A longer F2 horizon** (16-20 s, coarse far samples). Continuous and simple in structure. It multiplies F2's cycle
   cost on a host that already runs it at 2.5 Hz, and it keeps the seeds.
2. **A whole-route posture reference that F2 tracks** (chosen). Solved once per route with the full view; F2 stays
   small. It is a new layer with its own failure modes.
3. **Both.** Possible later; not needed to test the idea.

Within approach 2, the user's picks:

- **Authority:** the profile replaces the seeds outright. Seeds stay as a development switch, not as a fallback.
- **Finding the profile's shape:** a shortest-path search over a list of candidate postures, then a continuous
  smoothing optimization. Rejected: several continuous solves from different starts (seeds again, one level up).
- **Candidates:** the six qualified poses first, then a generated set that passes static screening. Plant
  qualification only if needed.
- **Recomputation:** on route changes and on trouble. Rejected: route changes only (no way out of a surprise once the
  seeds are gone) and a continuous rolling recompute (cost every second, and the plan may flip again).
- **Process:** this spec is written while 5B closes; code starts after 5B is merged.

## Design

### The profile

- **Grid:** route samples every `ds` (0.2 m to start), from the robot's arc length to the goal.
- **Step A, search:** a layered graph with one layer per route sample and one node per candidate posture.
  - **Nodes are priced, not dropped** (builder check 2). A candidate is placed on the route at the best of a few
    sideways offsets (0 and ±0.1 m to start), and pays heavily for any shortfall below B5's margins. 5B measured why:
    on the centreline no pose clears E3's gaps (best room a median -0.005 m), yet the robot passes them by shifting its
    base. The profile is a reference, never a feasibility gate; it does not refuse goals.
  - A node also costs its distance from the carry posture and its shortfall below a clearance target. The target is
    capped by what the best candidate achieves at that sample, as in 5B Task 12 (A).
  - **A transition spans as many samples as it needs** (builder check 1). At 0.24 m/s one 0.2 m step allows 0.5 rad per
    joint, and carry to upright is 1.74 rad, so single-step edges would forbid every swing. An edge from posture A at
    sample i to posture B at sample j exists when the joint speed limits allow the motion in the time the base takes
    from i to j. The postures interpolated along it are priced at their samples like nodes.
  - The first layer has one node: the robot's measured posture. Its edges follow the same rule, so the profile always
    connects to where the arm is.
  - Dynamic programming gives the cheapest sequence.
- **Step B, smoothing:** a continuous optimization of `q(s)` started from that sequence.
  - Cost: smoothness in `s`, distance from carry, clearance shortfall.
  - Constraints: joint ranges, static torque, B5's margins against the known world, and joint speed at the planned base
    speed.
  - It reuses F2's collision model, torque model and SCP solver.
- **A speed cap along the route** (user 2026-11-29). When a transition does not fit at the planned base speed, the
  profile caps the speed over that stretch, down to a standstill, so the base slows or waits while the arm moves. This
  keeps the ability to reconfigure in place that the hold-first seeds gave. F2's reference speed is the smaller of its
  own and the cap.
- **Result:** `q(s)` as a spline with the speed cap `v_cap(s)`, plus per sample the clearance it keeps. It is published
  with the route's id.
- **Margins in step B are slacked as in F2**, with the same weights: the smoothed profile may ride a tight passage's
  margin where nothing better exists.

### Candidates

- A list in configuration (data, not code): a name and six joint values per entry.
- **Start:** the six qualified poses (`qualified_payload.json`).
- **Generated set:** postures sampled between and around them (partial pans, partial tilts, lowered variants). A
  posture is kept only if it passes static screening at start-up:
  - joint ranges;
  - static holding torque within the configured limits (F2's torque model);
  - the panel clear of the robot's own body and of the ground by the qualification's margins.
- The two lists are separate configurations, so the runs can compare them.

### F2 with a profile

- The carry pull's target becomes `q(s)` at each sample's arc length instead of the fixed carry pose.
- Pose seeds are off (`seeds: [previous]`). With one plan per cycle, the commitment filter, the side rule and the retry
  have nothing to choose between.
- The passage clearance term (5B Task 12) stays a switch, off to start: the profile already optimizes clearance over
  the passage. If it is turned on, its target must come from a pose list that does not depend on the seeds
  (5B review I1).
- With no profile (switch off), F2 behaves exactly as today. Logs stay byte-identical.

### Recomputation

- **Route change:** always. A route update for the same goal that leaves the path ahead unchanged keeps the profile
  (matched by geometry, not by id; B5 announces every replan).
- **Trouble:** recompute from the robot's measured posture when
  - F2's published plan has been infeasible or held by B5 for `N` cycles (3 to start), or
  - the world ahead changes so that the profile's own clearance at some sample falls below B5's margins.
- A recomputed profile starts at the measured posture and, for the samples within reach, at the measured base pose
  rather than the route's (builder check 3): a base that ran wide or under-turned is what the recompute must see.
- **A trouble recompute covers a window** (the next 5 m to start) and ends on the old profile's posture there (builder
  check 4), so the plan far ahead stays put. If no sequence reaches that posture, the whole remaining route is
  recomputed.
- Recomputation is rate-limited (at most once per second to start) so a tight passage cannot make it fire every cycle.
- **When recomputing does not help** (user 2026-11-29): after three trouble recomputes for the same stretch without F2
  following again, the goal fails with a reason that names the arc length (as refused routes are reported today). No
  router re-plan, no silent wait for the timeout.

### Budget

- The profile must not delay F2. It runs outside F2's cycle; F2 keeps following the old profile, or carry when there
  is none, until the new one arrives.
- Targets to start, to be confirmed by measurement in the first task: search and smoothing together under 0.5 s for a
  15 m route on the Mac; under 0.1 s for a recompute over the next 5 m.

## How it is judged

On the 5B sets (door 60, gap 160, beam 20; 20 seeds per cell, realistic plant, lattice routes), three arms (builder
check 5):

- **A, the checkpoint-3 defaults:** the recorded `c7d` sets, not re-run (`docs/experiments/phase5b/medium_c7d.yaml`).
  Phase 5B's close made `tilt_w200` the shipped default (the passage clearance term and the inside side rule on,
  user 2026-11-29). Its recorded sets are reported beside arm A as the shipped defaults; they are not a fourth arm.
- **B, the best 5B setting:** `rule_w600` (user 2026-11-29), with its recorded sets and its recorded flaw: four runs
  lost in the 0.48 m straight gap against arm A, one of them with a grazing contact. Its side rule judges the
  whole plan, so it stops acting once the arm is already panned outside (5B review I3).
- **C, the profile:** seeds off, on arm A's other settings (the clearance term and the side rule off, set explicitly). The carry pulls keep their weights and pull toward `q(s)`.
  The six-pose list and the generated list each run the door set; the better one runs gap and beam.

- **Door:** the executed half-turn at least 0.7 m before the door plane (median); R4 58/60 or better; the hallway
  first goal not worse.
- **Gap and beam:** no cell clearly worse than arm A (one-sided Fisher, p < 0.05); beam 20/20.
- **Contacts:** no contact run.
- **Stability:** fewer homotopy label changes per approach than the best 5B setting.
- **Compute:** F2's cycle p99 below the best 5B setting's; the profile within its budget.
- **Clearance:** the panel's clearance at R4's frame not below the best 5B setting's.

A profile that meets the door bars but fails gap or beam is not a pass.

## Constraints

- ROS-free framework packages; C++ for runtime code, Python for tools.
- Every behaviour change behind a switch whose off value keeps the run logs byte-identical.
- Test-first, one commit per fix, a subagent review per task, ensembles for every judgement.
- The 2.5 Hz Mac profile is the reference; the 5 Hz profile must keep working.

## My calls (the user can override)

- The profile lives in `mobile_manipulator_medium`, beside the planner, and reuses its problem classes.
- `ds` 0.2 m; trouble after 3 cycles; one recompute per second at most.
- The clearance target and its per-sample cap are carried over from 5B Task 12 (A).
- The inside-of-turn preference is not coded as a rule. The search places each candidate on the route's actual pose
  through the turn, so an outside pan that runs into the outside obstacle is priced or dropped by the same clearance
  check. If runs show outside pans winning, a turn-side cost is added then.
- The longer-horizon compute check is dropped unless the user wants it: approach 2 does not depend on it.

## Left to the builder

- The spline form of `q(s)` and how F2 samples it.
- How the planned base speed along the route is obtained for the joint speed limits (F2's speed schedule is one
  source).
- The route-matching test for "path ahead unchanged".
- The generated candidates' sampling scheme.
- Where the profile runs (its own thread or a step in the session loop).
