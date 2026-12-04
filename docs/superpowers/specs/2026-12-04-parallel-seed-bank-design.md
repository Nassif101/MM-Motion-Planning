# F2's seeds side by side (review plan item 2, approach A)

Status: approved by the user (2026-12-04), after the user's agent's review (taken in 078ae5de). Branch `review-fixes`. Evidence:
[results.md, "Review plan item 2"](../../experiments/review-fixes/results.md).

## Why

F2 refines its seeds (the incumbent plan and pose seeds) one after another within a 0.28 s cycle. In the campaigns that
cycle is modelled by a fixed budget of 30 SCP iterations shared by the seeds (the reproducible stand-in for what the hot
MacBook does within the cap). The control runs showed:

- F2 with the iterations it asks for (budget 120, never reached) passes every gap run (160 of 160 against 155), B5 never
  falls back on an infeasible plan (1,526 cycles against 0), the smallest clearance doubles, and the door (57 of 60) and
  the beam (20 of 20) are unchanged.
- Those extra iterations sit in 3 to 5 % of the cycles, the ones that solve all six seeds: 80-90 iterations in all, no
  seed more than 15 (`scp.max_iter`). Serially they take F2's cycle p99 to 284 ms (door, 4 jobs), past the cap.
- Spending today's 30 iterations on five seeds instead (seeds only) loses the door (44 of 60).

Goal: give F2 those iterations within the cap by solving the seeds of a cycle side by side, so a six-seed cycle takes
about two seeds' time instead of six (81 % of the six-seed cycles are escalations: the incumbent and one seed, then four
more).

## Goals, non-goals, anti-goals

- Goal: the same plans F2 makes with an unlimited budget, computed in parallel; F2's cycle p99 under 75 % of the period
  (210 ms) under the real clock on this MacBook.
- Goal: reproducible campaign runs as today (a fixed stand-in for the clock), bit for bit across runs and job counts.
- Non-goal: more seeds per cycle (approach B: every seed every cycle). Possible later as `seeds_per_cycle` on top.
- Non-goal: the consistency items the adopted plan folded into item 2 (F2's yaw-acceleration row, dropping DAQP's
  `primal_init` path). They change plans, which would void the equivalence below; they follow as their own slice with
  their own gate (the builder's proposal; the user to confirm).
- Anti-goal: any change in which plan F2 publishes for a given set of seed results, or in the order it weighs them. The
  selection rules (merge, side and commitment rules, slowing, hysteresis, resume, rotation) stay as they are.
- Anti-goal: results that depend on thread timing in the campaigns.

## Constraints (from the code)

- Each seed's SCP is independent: `solve_scp` takes the problem by `const &`, its first QP is cold (no warm start), and
  later QPs warm-start from that seed's own previous QP. The DAQP solver object keeps the last working set between calls,
  so each worker needs its own solver; with that, a seed's result does not depend on which worker solved it or what it
  solved before.
- `MediumProblem` and `CollisionModel` hold no `mutable` state; FCL is called with per-call request/result objects; the
  static torque model is `const`. To be confirmed by a ThreadSanitizer run (Task 2 below).
- The cycle today: the seeds are the incumbent ("previous" or "hold"), this cycle's pose seeds in turn (one with
  `seeds_per_cycle` 1), and the retried passable seed when on. After the incumbent is solved, F2 adds every other pose
  seed when the incumbent turned infeasible after an ok plan, waits, or ends blocked (the escalation). A full multi-start
  (first plan, a new route with `seeds_per_cycle` 0, a request) solves every seed. Everything after the solves (`passes`,
  cost terms, merge, eligibility, the winner, resume, rotation) walks the results in seed order.
- The shipped config: 5 pose seeds, `seeds_per_cycle` 1, edge and retry seeds off: at most 2 seeds before the escalation,
  4 after it, 6 in a full multi-start.
- The session's campaigns use `iteration_budget` 30 with the solve cap lifted to 10 s; the ROS node and the session with
  `iteration_budget` 0 use the time cap only.
- The host: MacBook Air M4 (4 performance, 6 efficiency cores), fanless; the campaigns run 4 jobs at once.

## Approaches

- **(A) Parallelize what F2 already solves (chosen by the user, 2026-12-04).** The seeds of a cycle run side by side in
  two rounds (before and after the escalation); which seeds a cycle solves does not change. Reproduces the budget-120
  plans exactly; extra cores busy only briefly.
- (B) Every seed every cycle, in parallel: the recorded bank (gap 160, beam clearance 118 mm, door 53 against 54 by script
  success); six cores busy every cycle on a fanless host beside B5 and Unity. Not built; a config change on top of (A).
- (rejected) Five seeds within today's budget: no threads, but loses the door (44 of 60).

## Design

**Rounds.** A cycle solves its seeds in up to two rounds, each in parallel:

1. Round 1: the seeds known at the start (the incumbent, this cycle's pose seeds, the retried seed; every seed in a full
   multi-start).
2. Round 2, only when the incumbent's result calls for the escalation: the other pose seeds, built after round 1 as today
   (`pose_seed_named`, holding first when the published plan waits or is blocked).

The results vector keeps today's order (round 1 in seed order, then round 2 in seed order). Everything after the solves
runs on the planning thread in that order, exactly as today: `passes`, cost terms, `resume_` updates, the merge, the
eligibility rules and the winner. Only `solve_scp` calls run on workers. The escalation is decided from the incumbent's
own result and `passable`, captured when the incumbent is processed and before any later round-1 seed is merged (a merge
can swap a better seed into slot 0; review I2), as today's loop decides it at index 0. The round-2 seeds have other names
than round 1's, so building them after round 1's `resume_` updates changes nothing against today's order. The incumbent is
always solved. With `parallel_seeds` above 1, `capped` is set only when a seed is not started (its lane has no budget left
or the cycle's deadline has passed when its turn comes) or is interrupted; a lane that finishes at exactly 0 does not set
it (review I1: today's loop sets `capped` whenever the shared budget reaches 0, which would flip 1,578 escalation cycles of
the budget-120 runs and with them the new-route and full multi-start bookkeeping). `deadline_cut` and the `stale_reused`
path keep their meaning. With `parallel_seeds` 1 the loop is today's, unchanged.

**Workers.** A pool of `parallel_seeds` workers (a new `medium.yaml` key, an integer of at least 1), created with the
planner and joined at its destruction, held by pointer so the planner stays movable (`bench_setup` moves it; none with
`parallel_seeds` 1), each with its own dense QP solver: worker 0 takes the injected solver, the others are made with
`make_dense_solver(qp_backend, {qp_tolerance})`. The planning thread hands out a round and waits; a worker's exception is
carried back and rethrown on the planning thread. `parallel_seeds` above 1 is refused with a backend other than DAQP (the
OSQP backend keeps its scaling between same-shaped solves, so its results would depend on the worker's history; review I4).
`Eigen::initParallel()` is called when the pool is made. The library links `Threads::Threads`. With `parallel_seeds` 1 the
planner runs today's serial loop unchanged: the default stays 1 until the gates pass and the user changes it. Within a
round, seed i goes to worker i mod N (round robin, fixed); a worker solves its seeds in order.

**The clock and its stand-in.**
- Real clock (the ROS node, the session with `iteration_budget` 0): every seed gets the cycle's deadline as today; a seed
  the deadline cuts is dropped as today (`interrupted`). Round 2 starts when round 1 is done.
- Campaigns (`iteration_budget` B > 0): the budget models wall time with N cores. Each worker has a lane that starts the
  cycle at B iterations; a seed gets what is left in its lane when it starts, and spends from it. Round 2 starts every
  lane at B minus the iterations of round 1's longest lane (the time round 1 took). The waiting incumbent's share stays
  `waiting_iterations` as today, taken from its lane. This is deterministic: a lane's budget depends only on its own
  seeds' iteration counts, never on thread timing. With N = 1 it is today's shared budget exactly.
- With B 30 and N of at least 4 no seed of the shipped config is ever cut (every seed stops at 15; round 1 has at most 2
  seeds, one per lane, leaving round 2 at least 15 per lane with its at most 4 seeds one per lane; a full multi-start puts
  at most 2 seeds in a lane: 15 + 15). With N 2 or 3 the escalation's round 2 puts two seeds in a lane and cuts the second
  (the review replayed the budget-120 cycles: about 1,600 cut cycles in 235 of 240 runs). So with N of at least 4 the
  campaigns make the same plans as budget 120 did, and the recorded gap, door and beam sets stand for the outcome gate,
  checked by rerunning a sample. A larger `seeds_per_cycle`, or the edge and retry seeds, would need more workers or a
  larger B for the same. (Budget 120 never bound: 0 capped cycles in its 160 gap, 60 door and 20 beam runs,
  36,609 cycles; those runs are F2 without a budget.)

**Statistics.** `solve_s` stays the cycle's wall time (in the summary, as today: run logs carry no wall clock). New with
`parallel_seeds` above 1 only: in the Plans trace the lanes' iterations per round (deterministic); in the summary, with
`--profile-timing`, each round's wall time (review C1: a wall time in a Plans frame would break the reference logs'
repeatability). The summed `linearize_s` and `qp_s` stay sums over seeds (CPU time, not wall).

**Where.** `mobile_manipulator_medium` (planner, config, the pool, CMake), `medium.yaml` (the key, 1), the session and node
read it through the config; `--medium-config` variants set it in experiments. The campaign tools accept
`--iteration-budget 0` (the time cap only) for the timing set: `plant_campaign.cpp` and `plant_campaign.py` refuse it today
(review I3).

## Testing

- The lane budget as a pure function (unit tests: N 1 equals today's shared budget; rounds; a full multi-start with more
  seeds than workers; the waiting share).
- Equivalence: with `parallel_seeds` N and no binding budget, the planner publishes the same plans as with 1 and no
  binding budget, bit for bit, over the closed-loop tests' scenarios (a door, a gap, a passage with escalation, a full
  multi-start); with `parallel_seeds` 1, the reference logs stay EQUAL.
- Repeatability: the same cycle planned many times with N workers gives the same plan; one ThreadSanitizer build of the
  medium tests with the vendored DAQP instrumented too, on the door and gap obstacle cases (once, in the container, not in
  the regular suites); the system FCL and libccd are not instrumented, so their use is audited for global state instead.
- The lane rules' edge cases: a lane that finishes at exactly 0 leaves `capped` unset; the escalation is decided from the
  incumbent's own result when a round-1 seed merges into slot 0; N 2 and 3 cut where the rules say.
- Campaign check: 10 runs of the recorded budget-120 sets (gap and door) rerun with `parallel_seeds` 4 and budget 30 are
  the same, field for field (and 2 of them with 6).

## Gate (as adopted, 2026-12-03)

- Outcomes: gap at least 158 of 160 with `straight_4` at least 19 of 20, no loss on door and beam: met by the budget-120
  sets once the campaign check shows the same plans.
- Clock: F2's cycle p99 under 210 ms under the real clock on this MacBook, and no more cycles cut by the deadline
  (`deadline_cut`) than with `parallel_seeds` 1: a timing set (the door's three cells x 5 seeds and the gap's eight cells x
  2 seeds, `iteration_budget` 0), `parallel_seeds` 1 against 4 and 6, one job at a time, no Unity, the first and last
  runs compared for heat. This is a lower bound: the session plans while the plant and B5 wait, so F2 has the performance
  cores to itself (review I3). The same set at 4 jobs at once is the contended side. Live under ROS beside B5 and Unity,
  where F2 would share the performance cores and spill onto the slower efficiency cores, is not measured here: the user
  decides whether the default changes on these two measurements or after a live check.
- Real-clock runs are not reproducible (no budget, `fixed_latency_s` unset): the arms are compared by their distributions,
  not run for run.
- Then the user decides the default; changing it changes the reference logs (re-frozen on the user's word) and F2's
  frozen baseline (the comparability log).

## Left to the builder

The pool's mechanism (a small fixed pool with a per-round barrier is enough), how round results are collected, the trace
fields' names, the timing set's exact runs, and the ThreadSanitizer build's setup.

Review (the user's agent, 2026-12-04): 1 Critical, 4 Important, 2 Minor, all taken into this version: the round wall times
out of the run log (C1); N of at least 4 for the equivalence and `capped` only for skipped or interrupted seeds (I1); the
escalation from the incumbent's own result (I2); the timing gate's budget 0, deadline cuts, heat and contention (I3); the
backend, Eigen and ThreadSanitizer scope (I4); movability, exceptions, the injected solver and Threads (M1); N 4 against 6 in
the timing set (M2).
