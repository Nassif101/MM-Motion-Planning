# Phase 6: the final run, the ablations, the timing (design)

Date: 2026-12-10; checked against the campaign revision's outcome 2026-12-11 (Section 10). Status: accepted by the
user 2026-12-10; the changes of Section 10 are for the user's check with the plan; the rulings of
Section 11 (2026-12-11, after the plan) change the hosts' roles. Branch: `phase6` (on main
d25901a7 = the tag `pipeline-frozen-2026-12-11`; documents only).
Context: [roadmap](../../roadmap.md) "Phase 6" with its "Scope (user decision 2026-12-05)", Section 7 (computational
evaluation plan), the decision-log entries of 2026-12-05 (Phase 6 is a statistics phase), 2026-12-09 (spec 3: the
follow-ups left to the final run's planning) and 2026-12-11 (the campaign revision), and the comparability log's
freeze row; [the spec 3 design](2026-12-09-mujoco-ros2-bridge-design.md); [the campaign revision's
design](2026-12-09-campaign-revision-design.md) and its [results](../../experiments/campaign-revision/results.md)
("Task 11", "Task 12", "The freeze"); [the final corpus](../../experiments/campaign-revision/corpus_final.json).

## 1. Intent

Phase 6 produces the numbers of the thesis's evaluation chapter on the frozen pipeline. It has three jobs.

1. **The final run.** Every method (B1-B4, B5 alone, F2) on the final cell list, 20 seeds a cell: the main tables
   (RQ1, RQ2, RQ3).
2. **The ablations.** One switch at a time from the frozen default, over switches that exist: which parts of the
   pipeline matter (RQ2, RQ4).
3. **The timing.** The computation time of each layer of the framework on one named computer, against that layer's
   period: whether the hierarchy runs in real time on a CPU (RQ4).

Why one design: the three share the corpus, the seeds, the computer and the statistics. The campaign revision left
the seeds, the rate profile and the table rows to "the final run's plan"; spec 3 left the baselines' run setup there.
This is that plan.

Why now: it is the last step of the roadmap. The pipeline is finished by the campaign revision; nothing here changes
it.

## 2. Goals, non-goals, anti-goals

**Goals**
- The main tables: per cell and per set, each method's goals reached, contact runs, smallest true clearance and
  traversal time, with intervals, on the campaign revision's `corpus_final.json`.
- F2's rate and `parallel_seeds` in the main tables, decided on the PC: 5 Hz is tested first and used if it gives
  better results (user, 2026-12-10 and 2026-12-11; the rule is in 5.3).
- Fourteen ablations (5.6), each on the sets it can affect, named here before any run.
- Timing tables for B5, F2, perception and the stop check on one reference host: mean, median, p90, p95, p99, max
  and the share of cycles over the budget (roadmap 7.2), plus the load of a whole run.
- B1-B4 on the plant through spec 3's bridge, several stacks side by side, with a rule for runs the stack itself
  spoiled.
- A results file, the roadmap's records, and the data in a form the thesis workflow can cite.

**Non-goals**
- No implementation and no tuning (user, 2026-12-05). Whatever a run shows is reported. Section 3 lists the only
  kinds of change this phase may make.
- No asynchronous medium planner here. It is an optional spec of its own, built beside the campaign path while the
  final runs occupy the PC (user, 2026-12-10).
- No timing study of B1-B4. RQ4 asks about the hierarchy's layers.
- No live run of the whole loop at 1x with real compute. The campaigns' simulated plan delay plus the measured
  compute times answer RQ4 (user, 2026-12-10); the thesis states that the simulation waits for the planner.
- No combinations of switches (no factorial design).
- No new cells, no change to the corpus beyond the door missions of 5.4.
- No Unity results. E5's Unity check (decision 2026-11-22) closes as a recorded limitation: the plant carries the
  tables (decision 2026-11-07, ADR 0024).
- No motion feedforward, no delay-aware MPC beyond E2's tracking model, no simulation-time watchdog: the three
  execution items the roadmap left to this planning. The first two are future work; the third concerned Unity's
  controllers, whose ROS path is unmaintained since ADR 0024, and closes.
- No thesis text. The introduction's open edits (contributions 2 and 3) stay with the thesis workflow.

**Anti-goals (a failure even if it works)**
- A table that mixes hosts, tags or seed counts.
- A timing table taken from runs that shared the machine with other runs.
- Choosing an ablation's cells, or the rate, after seeing the results by a rule not written here.
- Rerunning a failed run until it passes. Only the invalid-run rule of 5.4 allows a rerun.
- Any change to planner, controller, perception or plant code.

## 3. Constraints

- **The frozen pipeline.** Everything runs at the tag `pipeline-frozen-2026-12-11` (main d25901a7). This phase may
  change only:
  1. tools under `tools/` (runners, statistics, tables);
  2. measurement code in the campaign session's summary and timing record, proved harmless by reference logs EQUAL
     (`tools/plant/check_reference_logs.py`) against the same build without it;
  3. configuration files that differ from a frozen one only in the ablated keys (the diff is the evidence);
  4. the baseline mission scenarios of 5.4 (user ruling, 2026-12-10).
  Anything else stops the phase for a ruling.
- **Hosts** (user, 2026-12-09 and 2026-12-10). The final runs and the timing run on a PC, not on the fanless Mac.
  - **The reference host: the Ryzen 7 7800X3D with a native Linux boot** (my recommendation, 2026-12-10). Its eight
    cores are equal and nothing sits between the process and the hardware. It is available in three weeks at the
    earliest. Every table of record comes from it.
  - **The Mac** carries the preparation (the tools, the door missions' trial, a dry run); the phase then pauses
    until the Ryzen is ready (user, 2026-12-11; Section 11). Its numbers enter no table of record but the Mac half
    of the host transfer check.
  - **The Intel i5-14600KF** (Windows and Docker Desktop/WSL2 only) is not used: its rehearsal is dropped (user,
    2026-12-11). It stays possible for the optional second host's timing (5.7).
  - The university's cluster, perhaps in one or two months: 5.10.
- **Outcomes do not depend on the host's speed; timing does.** The in-process campaigns hand F2's plan over a fixed
  simulated delay after it is asked for (the profile's `solve_cap_s`, with the iteration budget of 30) and record the
  real solve time beside it. B1-B4 run as real ROS stacks against the bridge's clock and do depend on load.
- **Bitwise results are per host.** The Mac's reference fingerprints (arm64) cannot be expected on x86-64: the F2 +
  B5 loop is chaotic at rounding level (decision 2026-11-05). The PC gets its own reference logs at the tag.
- **Single-core speed.** The desktop CPUs are not clearly faster per core than the Mac's; they have more cores and do
  not throttle. A serial F2 solve may miss the 5 Hz timing limit on the PC. `parallel_seeds` is the existing lever
  (5.3).
- 20 seeds a cell for every method (user, 2026-12-10): seeds 1-20, the seeds every ensemble since 5B used.
- The project's rules: reviews before long runs; a running ensemble is checked about every 30 minutes for wrong
  outcomes per cell and stopped early if off; problems and decisions are recorded as they are solved; compact
  stages with checkpoints; no commits on main.

## 4. Approaches considered

**The layout of the ablations.**
- (A, chosen by the user 2026-12-10) One switch at a time, each on the sets it can affect, with the core set always
  as a control. Short tables with one question each; about a third of the runs. The sets are fixed in 5.6 before any
  run, which answers the objection that cells were picked.
- (B) Every switch on the whole corpus. Nobody can question the cells; about 13 core-hours a switch; long tables that
  mostly show no difference.
- (C) A factorial design over the switches. Rejected: the runs multiply and the thesis asks no interaction question.

**The evidence for RQ4.**
- (chosen) Measured compute per layer against its period, the check that F2's real solve time stays under the delay
  the campaigns assume, and the load of a whole run.
- A live loop at 1x with real compute. Needs F2 on its own thread (F2 solves inline today; spec 3's cross-check ran
  at 0.05x for that reason). The user judged the two equivalent given the measured times; the threaded planner is
  the optional spec.

**Where the phase runs.** Everything on the PC (chosen); outcomes on the Mac and timing on the PC (two hosts in the
tables, B1-B4 slow on the Mac); everything on the Mac (timing from a throttling laptop).

**The rate of F2 in the main tables.** Decided on the PC by testing 5 Hz first (chosen by the user); qualifying 5 Hz
on the Mac before the freeze (my earlier proposal, not taken); 2.5 Hz fixed with 5 Hz as an ablation row only.

## 5. Design

### 5.1 The run record

Every run set carries a manifest: the tag and commit, the corpus file's checksum, the configuration files'
checksums, the host (CPU model, cores used and pinning, memory, operating system, kernel, Docker and WSL versions,
power plan or governor), the container image's digest, the build type, the seeds, the number of runs side by side,
the date. The tables are generated from manifests, never from loose directories. A table names its host and tag in
its caption.

**One condition per directory.** A run set is one method, one route source, one condition and one configuration:
`experiment_runs/phase6/<stage>/<run set>/`. The statistics tools refuse a directory that holds one cell under two
conditions (kind, routes, perception, the medium and the B5 configuration; the four-joint runs are of kind `f2`
too), so F2's and B5 alone's runs, the given and the perceived runs, and every variant go to directories of their
own.

### 5.2 Stage 0: the preparation, the rehearsal, the reference host's bring-up

**On the Mac, from the plan's approval,** at the tag (the Intel's stage is dropped, Section 11; the rehearsal is the
reference host's first step, and the Mac makes a dry run of a few cells with one seed):
- the tools of this phase: the run matrix and its runner, the side-by-side baseline runner with the invalid-run
  rule, the manifests, the table generator, the measurement code of 5.7, the option that writes a host's reference
  file;
- the door missions' alignment step (5.4), tried there first;
- **the rehearsal:** every stage of this design end to end with two seeds a cell, every method, every ablation
  variant, the timing protocol, the tables. It finds what breaks before the runs of record. Its numbers are not
  results.

**What a PC needs adapted** (part of this stage; nothing in the planners, the plant or the bridge is rewritten: they
are C++ built inside the Linux container, which supports x86-64 natively, and the HPIPM vendor build picks the x86
kernels itself):
- the host-side tools call the container by a fixed name (`plant_campaign.py`, `medium_bench.py`,
  `model_rollout.py`, `compare_lidar.py`); the name becomes an argument everywhere, or the tools run inside the
  container;
- the Mac's habits in the runners and the runbook: `caffeinate` (a sleep inhibitor or the desktop's power settings
  instead), the host facts read for the manifest;
- the number of runs side by side for the host's cores, and one container per ROS stack (5.4);
- the build as the tag defines it. No host-specific compiler flags are added: they would change the arithmetic.
  The manifest states the flags.
Phase 6's runs are headless and need no viewer. The Ryzen PC does need the Unity viewer later: development
continues on it (user, 2026-12-10). That setup is not part of this phase's runs. Ruled 2026-12-11: the PC keeps two boots, native
Linux for the runs of record (headless, the container only) and Windows for development, the viewer and the demo
(AGENTS.md's supported host). The Unity Editor is not set up on Linux.

**On the reference host, at the tag:**

1. The repository and the development container; the build at the tag; the test suites.
2. **The PC's reference logs** at the tag, then the same after the measurement code of 5.7 is added: EQUAL.
   `check_reference_logs.py` only compares today; it gains an option that writes a host's reference file (a tool
   change). The set is the tag's five runs (`docs/experiments/campaign-revision/reference_logs.json`: phase 5B's
   three and one perceived run per tilted cell).
3. **The host transfer check.** A probe set of the final corpus (three door cells, two gap cells, two beam cells,
   two worker cells and the two tilted cells; F2 at the tag's defaults, perceived, 20 seeds) is run on the Mac at
   the tag and on the PC: no cell group differs in goals reached or in contact runs (Fisher's exact, two-sided,
   p < 0.05, each on its own; user, 2026-12-11: one contact run more on a host is likely chance, so every
   difference in contact runs is printed and only a significant one is flagged). The Mac's earlier ensembles are not used: they ran before the tag. A difference stops the phase for a
   ruling: it would mean the results depend on the host beyond rounding.
4. **The run matrix.** One file, `docs/experiments/phase6/run_matrix.json`, derived from `corpus_final.json` and
   the freeze row. The corpus gives, per cell: the set, the methods (`b1` to `b4`, `b5`, `f2`, `f2_4joint`), each
   method's expected outcome (`reached`, `no_plan`, `not_reached`, `blocked`), the route source (`lattice` or
   `own`) and the cell's flags (`synthetic`, `movers_no_yield`). No cell of the final corpus has a goal script or a
   map error. The freeze row gives the tag's defaults and that the stop check is on (`--stop-check`, a command-line
   flag in no configuration file). The matrix adds what neither holds: the conditions, the run sets and their
   directories (5.1), and the ablation variants. `plant_campaign.py` takes the kinds, the routes and
   `--movers-no-yield` per invocation, not per cell: the matrix's runner turns each run set into invocations with
   `--cells`. The matrix is reviewed with the tools and is the only input of the runners.
5. **The switch audit.** Each ablation variant of 5.6 runs one smoke cell at the tag. A switch that no longer runs
   is reported at checkpoint 1 and is then cited from its old record or dropped. It is not repaired.

### 5.3 Stage 1: F2's rate and `parallel_seeds`

The freeze left both to this phase (user, 2026-12-11). The tag's defaults are 2.5 Hz (`medium.yaml`, delay 0.28 s)
and `parallel_seeds: 1`. The other values are the 5 Hz profile (`medium_5hz.yaml`, delay 0.14 s) and four seed
workers. Four workers at the campaigns' iteration budget of 30 make, bit for bit, the plans of serial F2 with a
budget of 120 (2026-12-04): F2 as it plans when the budget does not cut its solves short. The budget of 30 stands
for the hot Mac's compute. So there are four candidates: (2.5 Hz, 1), the tag's; (2.5 Hz, 4); (5 Hz, 1); (5 Hz, 4).

1. **The timing limit** on the reference host (5.7's protocol, the timing set), per candidate: F2's real solve time
   p99 at most 75 % of the profile's cap, 210 ms at 2.5 Hz and 105 ms at 5 Hz (user, 2026-12-10: the convention of
   5B and of the gate of 2026-12-04, not the 75 % of the period of 2026-11-01). The cap is the delay the tables
   assume, so the share of solves over it is reported as well.
2. **The outcomes.** F2 on its forty-three cells of the final corpus, 20 seeds, given and perceived, for every
   candidate that passes its timing limit. These are the final run's F2 rows for the chosen candidate and the rows
   of ablations A1 and A2 for the others, so nothing is run twice.
3. **The rule** (loosened by the user on 2026-12-11: "if we can get 5 Hz on the PC then it is better"; the first
   version asked for a shown gain and let one more contact run in any set veto a change). A changed candidate must
   pass its timing limit and must not be worse. It is worse in a set and condition when it reaches significantly
   fewer goals there (paired by cell and seed, the exact McNemar test, Holm over the sets and conditions, p < 0.05)
   or has significantly more contact runs there (the exact McNemar test on the pairs' contacts, p < 0.05 in that
   set and condition, not adjusted: the stricter reading for contacts). It is worse over all sets of a condition
   when the same two tests on all the condition's pairs say so (p < 0.05, not adjusted): a small loss in every set
   counts, although no set shows it alone. A condition without a pair is no evidence and stands against the
   change. The rate is judged first, at one seed worker: 5 Hz is the design rate and is taken when it is not
   worse. If 5 Hz misses its timing limit with one worker, it is judged at four, against 2.5 Hz at four and
   against the tag's candidate, and is taken with four workers when it is worse than neither; if 2.5 Hz at four
   misses its own limit, that reference is missing and 2.5 Hz stays. Then `parallel_seeds` at the chosen rate:
   four workers cost threads, so they must also be better in at least one set and condition (p < 0.05, not
   adjusted) and reach more goals over all pairs of both conditions than they lose. "Not worse" does not chain
   over two steps: 5 Hz with four workers differs from the tag in both switches, so it must also be not worse
   than the tag, or one worker stays. The candidates' table prints every difference the rule judged, with its
   interval, and names what it saw and did not count as a veto. The user names the profile at checkpoint 1; the
   rule's result is the proposal.
4. **Known before the runs.** The tilt seeds have never run at 5 Hz on the tilted cells. At 2.5 Hz a rotation over
   six seeds (2.4 s) outlives the 2.0 s an interrupted seed's iterate is kept; the 5 Hz profile does not have that.
   The tilted set is in the rule like every set.

**Checkpoint 1 (stop for the user):** the host transfer check, the switch audit, the candidates' timing and outcome
tables, and the rule's result. The user names the main-table profile. A value other than the tag's gets a row in
the comparability log and is named in every manifest. From here "the default" means that profile; the ablation
variants are derived from it.

### 5.4 Stage 2: B1-B4 on the plant

- **The door missions** (user ruling, 2026-12-10). On the plant B3 and B4 reconfigure and then stall in the 1.05 m
  door: the drive before the door ends 5 cm off the centre line inside RPP's goal tolerance, the next plan does not
  re-centre, and the 0.05 m stop zone meets the lidar's noise at the jamb (spec 3 results, checkpoint 2). The fix is
  on the scenario side only: an added alignment step, a `navigate` step to a pose on the door's centre line before
  the drive through it (`scenarios_site_v2.yaml`; the in-process runs never read a mission's steps). The goal
  tolerance is Nav2's `xy_goal_tolerance` (0.15 m), a controller setting, so the ruling's other form, a tighter
  tolerance, is not available. No controller, costmap or collision-monitor setting changes. It is tried on three
  seeds of `v2_door_105_mission` for B3 and B4. If the stall clears, every door mission of the corpus gets the same
  step, in its own commit, and the comparability log gets a row. If it does not, the stock
  result stands and is reported as the stock stack's brittleness. The stock result is stated in the text either way.
- **Stacks side by side.** One container per stack (my call): no shared ROS graph, and a stack's stop cannot reach
  another's processes. The number side by side is the largest at which a probe set (four cells, one per baseline)
  shows what the single stack shows: achieved factor 1.0, late steps under 1 %, no stall, the controller loop rates
  of the single run. Spec 3 saw the loop rate drop with MoveIt beside Nav2; that is the load to watch.
- **Faster than real time.** Default 1x. A baseline may run at 2x or 3x only if, on three cells and five seeds, its
  outcomes, times and clearances at that factor cannot be told from 1x and the rates above hold.
- **The invalid-run rule.** A run is invalid, not failed, if the stack itself spoiled it: a stall of the bridge, late
  steps of 1 % or more, an arm controller that did not come up, a crashed process that is not the method's own
  abort. An invalid run is rerun up to twice with the same seed; all attempts are kept and counted in the table's
  notes. Nothing else is rerun.
- **Where they run** (the corpus's `methods`). B1 and B2 on twenty navigate cells: thirteen of the core, six of the
  workers (not the cut-in and the walk-in, whose movers do not yield: the bridge has yielding movers only; user,
  2026-12-11) and the unknown pallet. B3 and B4 on the three missions only, whose script they need
  (`v2_door_105_mission`, `v2_through_building_mission`, `v2_scaffold_tunnel_mission`). None on the low passes, the
  tightness cells or the tilted cells.

### 5.5 Stage 2: the final run and the main tables

- **Methods, routes and conditions.** F2 and B5 alone (`--b5-only`) run in process on forty-three cells (every
  cell but the three missions), on the corpus's route source for the cell: generated (lattice) routes on the core, low-pass, worker and
  unknown-obstacle sets, the cell's own `route:` on the tightness and tilted sets. Both drive the same route source
  in every cell, in the given and in the perceived condition. This rests on the campaign revision's Task 11 (B5
  alone on generated routes; the user's ruling there, 2026-12-10), which replaces the two kinds of rows this design
  first held. Recorded routes are not used. `f2_4joint` runs on the two tilted cells.
- **The missions are B3's and B4's alone** (user, 2026-12-11). The in-process runs do not read a mission's steps.
  On `v2_door_105_mission` and `v2_scaffold_tunnel_mission` the tables set B3 and B4 beside F2's and B5 alone's runs
  of the navigate cell with the same start and goal (`v2_door_105_nav`, `v2_scaffold_tunnel_nav`), and say so;
  `v2_through_building_mission` has no F2 or B5 row. B3 and B4 therefore have three cells in the tables.
- The full pipeline is F2, perceived (RQ3); the given condition is its control. F2 against B5 alone, cell by cell
  and seed by seed, is RQ2's comparison.
- **B5 alone has no worker policy** (the policy needs the medium layer). On the worker set the difference between
  F2 and B5 alone therefore holds the medium layer and the policy together; the tables say so, and A12 separates
  the policy within F2.
- The stop check is on in every in-process run, as the freeze record states; realistic mode throughout; the given
  condition runs without the lidar.
- **B1-B4** as in 5.4; each plans its own route with its own footprint and map layers (campaign revision 5.5). An
  expected outcome is the scenario's property: a baseline's known fault on the plant counts as a failed run, not as
  an expectation met.
- **Tables.** One per set (core, low passes, tightness, workers, unknown obstacles, tilted): per cell and pooled, for
  each method the goals reached out of 20, the runs that met the cell's expected outcome for the method (they differ
  where the corpus expects `no_plan`, `not_reached` or `blocked`: B1 and B2 at the doors plan no route by
  construction, F2 reports "blocked" where the worker stays), the runs with a contact, the smallest true clearance,
  the median time of the runs that reached, the end states of the others (stall, timeout, abort, off goal). A
  summary table over the sets. Claims about a method's capability use goals reached; the expected outcome shows
  whether a method did what the scenario allows it.
- **Tilt seeds admitted, per cell** (owed by the campaign revision: only its control cells were checked for
  admissions): for every F2 run set, the runs and cycles in which a tilt seed was admitted.
- Further columns come from what the summaries already hold (re-plans, F2's infeasible share, B5's fallback cycles,
  the perception counts); no new planner output is added for a column.

### 5.6 Stage 3: the ablations

Each row changes one switch from the default. It runs on the core set's thirteen navigate cells (the control, and
the doors) and on the sets the table names, seeds 1-20, in the perceived condition, on the corpus's route source.
The default's runs are the final run's. "Timing" means the variant also runs 5.7's protocol.

| # | Switch | Default against variant | Sets | Timing |
|---|---|---|---|---|
| A1 | F2's rate | the main-table profile against the other | whole corpus (Stage 1's runs) | yes |
| A2 | `parallel_seeds` | the main-table value against the other (1, 4) | whole corpus (Stage 1's runs) | yes |
| A3 | the same plans made serially | four workers at budget 30 against one at budget 120 | none (the plans are A2's) | timing only |
| A4 | arm joints in F2 | six against the four-joint profile | tilted, tightness, low passes | yes |
| A5 | F1 and F3 against F2 | dense and MINCO against Bezier | the f1-f3 record's cells | see below |
| A6 | B5's mid-stage rows | off against on | tightness, tilted, low passes | yes |
| A7 | F2's contact-point rows | off against on (`contact_points`) | tightness | yes |
| A8 | B5's solver | HPIPM against OSQP (`solver.backend`) | tightness | yes |
| A9 | B5's horizon | 20 stages against 10 and 30 (`horizon`, at `dt_s` 0.1) | tightness, workers | yes |
| A10 | the stop check | on against off | workers, unknown obstacles | yes |
| A11 | B5's tracking model | on against off (`--tracking-model none`) | tightness, tilted | no |
| A12 | the worker policy | on against off | workers | no |
| A13 | the medium layer | F2 against B5 alone | whole corpus (the final run's rows) | yes |
| A14 | the tilt seeds | on against off (`passage.tilt_seeds: []`) | tilted, tightness, low passes | yes |

- A4: the four-joint profile (`medium_4joint.yaml`) is the comparison option qualified in Phase 5A. It also has 8
  segments in place of 6 and no tilt seeds (`passage.tilt_seeds: []`: its mask does not plan wrist_1); the table says
  both, and names A14's run set as the six-joint reference without tilt seeds. It is used as it is, the one exception
  to "the ablated keys only".
- A5: F1 (dense) and F3 (MINCO) are configurations of the medium layer (`docs/experiments/f1-f3/` on branch
  `f1-f3`: cubic with 50 segments; quintic C4 with 6). They are derived again from the default and rerun on that
  record's cells. F1's solve was 25 to 50 times over the cap on 2026-12-01: its outcome rows hold under the fixed
  delay only, and its timing row says so.
- A7: B5 has no contact-point switch in its configuration (`collision.contact_points` is not read from the file), so
  the ablation is F2's rows only.
- A8: B5's second QP iteration is not ablated. It is skipped when the first solve took more than a share of the
  period in wall time (`iter2_budget`), so its outcomes depend on the host and its load. Phase 4B-B's record
  (2026-10-23, the second iteration dropped) is cited.
- A9: B5's grid is uniform; `horizon` and `dt_s` are its only keys. `dt_s` stays (it sets the collision stages). The
  stop check derives its sweep from the same keys and follows. F2's horizon is not varied: its segment count and
  collision samples are tuned to it. At 10 stages the plan is 1.0 s long, so the slack gate's resume check (2.0 s) is
  clamped to 1.0 s; the table says so.
- A2 and A3: four seed workers at the budget of 30 make the plans of one worker at a budget of 120, bit for bit. A2
  shows the gain in outcomes and the solve time with threads; A3 times the same plans made on one thread and checks
  one cell's fingerprints against A2's. A3 adds no outcome runs.
- A14: the tilt seeds are the campaign revision's addition (two seeds, offered only before a passage). Its Mac
  ensembles gave 10 and 4 of 20 without them and 20 and 19 with them on the two tilted cells.
- A13 is RQ2's comparison; it is listed so the ablation chapter is complete, and adds no runs.
- A variant that needs a configuration file gets one that differs from the default's in the ablated keys only.
- The campaign revision's four-joint and B5-alone runs of the tilted cells are Mac runs. They are run again on the
  PC: a table holds one host.

### 5.7 Stage 3: the timing

**The protocol.** On the reference host, one run at a time, nothing else running, the process pinned to fixed
cores, after one warm-up run. The timing set: about eight cells, one per regime (open yard, a 1.05 m
door, a gap, a low beam, door then beam, a worker crossing, the unknown pallet, a tilted cell), given and perceived,
seeds 1-5. The runs use the campaign's own settings (the iteration budget, the fixed delay), so their log
fingerprints must equal the final run's for the same cell and seed: the timed computation is the tabled one.

**What is recorded,** per cycle, as raw samples in a side file of the run (never in the run log, which stays
deterministic):
- B5: linearization, collision rows, setup, QP solve, the whole cycle (the controller's `CycleTiming` holds these),
  and the cycle with the stop check;
- F2: the solve per cycle (recorded today), and each round's wall time with `parallel_seeds` above 1;
- perception: the update per scan; the stop check per call; the route search per tick;
- the plant's own step and the lidar's ray casting, to subtract the simulator from the load.
Per run: the process's CPU time and peak memory, taken by the campaign tool from the operating system.

The session records part of this today (`--profile-timing`: p50, p99 and max of B5's solve and cycle; F2's solves as
a list). Writing the raw samples and B5's breakdown is the measurement code Section 3 allows.

**What is reported** (roadmap 7.2, 7.3):
- per layer, pooled over the timing set and per regime: mean, median, p90, p95, p99, max, and the share of cycles
  over the budget. Budgets: B5's cycle with the stop check against 20 ms; F2's solve against its cap (the delay the
  campaigns assume) and against 75 % of it; perception against its 30 ms budget;
- the load: CPU seconds per simulated second for the whole process and without the simulator's share, and peak
  memory;
- the same tables for each timing ablation (three seeds).

**The second host (optional).** The protocol repeated on the Intel gives a second set of tables, marked with its
setup (WSL2, the cores used), never merged with the reference host's. Timing recorded during the many-at-once
campaign runs is reported only as "under load".

### 5.8 Statistics

- A proportion (goals reached, contact runs): the count, and the Wilson 95 % interval per cell and pooled per set.
  Claims are made per set; a single cell of 20 runs is shown, not argued from.
- In-process variants against the default, and F2 against B5 alone: paired by cell and seed (the same start
  perturbation and noise seed), the exact McNemar test on goals reached.
- B1-B4 against the others: unpaired (Fisher's exact), since a ROS stack's run is not reproducible bit for bit.
- Time and clearance: the median with a bootstrap 95 % interval; times are compared only over the pairs in which
  both sides reached, and the tables say so.
- Within one table's family of comparisons the p-values are Holm-corrected. Effect sizes and intervals are shown
  first; p-values second.
- The existing tools (`perception_stats.py`, `phase5c_stats.py`, `compare_variants.py`) are reused where they fit;
  one table generator reads the manifests and writes Markdown and CSV.

### 5.9 Outputs and records

- `docs/experiments/phase6/results.md`: the tables, the problems and decisions table, each checkpoint's outcome.
- The tables as CSV with their manifests beside them, for the thesis workflow (`thesis/evidence/`: commit, corpus,
  host and seeds per claim). Claims I-20 and I-22 stay for the author to move.
- The roadmap: the Phase 6 outcome, the decision log (the rate, the door missions, each dropped or cited switch),
  the comparability log (the PC as the tables' host; the door missions), the closed deferred items of Section 2.
- The runbook: the PC's setup, the side-by-side baseline runner, the timing protocol.
- The runs of record are kept: each run set packed with its manifest and copied off the PC to the user's backup
  before the phase closes (the run data are in no repository).

### 5.10 The optional extensions

- **The cluster** (user, 2026-12-10): if it becomes available, seeds 21-50, F2 and B5 first; B1-B4 only if the ROS
  container runs there. A 50-seed table replaces its 20-seed table only when complete for every row of that table.
- **The asynchronous medium planner:** its own spec, not planned here.

## 6. Stages and checkpoints

0. **Preparation on the Mac** (5.2): the tools, the measurement code, the door missions' trial, a dry run, a
   whole-branch review. **Checkpoint 0:** the dry run's findings and the door missions' trial; then the phase
   pauses until the reference host is ready. Its bring-up and the rehearsal open Stage 1.
1. **The rate and `parallel_seeds`** (5.3). **Checkpoint 1:** the user names the main-table profile.
2. **The baselines' setup, then the final run** (5.4, 5.5). The runner and the table tools are reviewed before the
   long runs start. **Checkpoint 2:** the main tables.
3. **The ablations and the timing** (5.6, 5.7). **Checkpoint 3:** the ablation and timing tables.
4. **The records** (5.9), the whole-branch review, the merge on the user's word. The second host's timing and the
   cluster's seeds are appended if those runs are made.

Stages 1 to 3 run on the reference host. The timing runs have it alone, and so do the baseline runs (the user's
ruling of 2026-12-11: no in-process run set beside a ROS stack); the other in-process run sets may share it.

## 7. Left to the builder

- The order within a stage and what runs at the same time, within "timing runs have the machine alone".
- The alignment step's pose and where it enters each door mission.
- The timing set's cells, within "one per regime", and the form of the raw-sample file.
- The pinning mechanism, and how the host's facts are read into the manifest.
- The table generator's name and layout; which existing tool is extended.
- How one container per stack is started and stopped, and the probe set's cells.
- The names of the variant configuration files.

## 8. Decisions

**The user's.**
- 2026-12-05: Phase 6 is statistics on the finished pipeline; the list of ablations.
- 2026-12-09: the final runs and the timing on a PC. RQ4 by measured compute; no live 1x run needed.
- 2026-12-10: the asynchronous planner as an optional spec. 20 seeds a cell, 50 only on the cluster. Layout A. The
  tracking model and the worker policy join the ablations. The door missions get a scenario-side fix. The rate is
  decided on the PC, 5 Hz tested first and used if better. F2's timing limit at 75 % of the cap. Native Linux is
  possible on the Ryzen only. B5 alone on generated routes, ruled in the campaign revision (2026-12-10): it
  replaces the two kinds of rows first chosen here.
- 2026-12-11 (the campaign revision's close): F2 and B5 alone do not run the three missions; B1 and B2 do not run
  the cut-in and the walk-in; this phase decides `parallel_seeds`' default and F2's rate; the final run reports the
  tilt seeds admitted per cell.

**My calls, for the user to check.**
- The Ryzen with native Linux as the reference host; the Intel for the preparation and the rehearsal; the fallback.
- One design for the final run, the ablations and the timing.
- The rule that makes "better" exact (5.3): the four candidates, the rate judged first and `parallel_seeds`
  second. As first written the tag's value stayed where nothing was better; since 2026-12-11 the rate is taken
  when it is not worse, and only `parallel_seeds` needs a gain.
- The host transfer check and its stop (5.2).
- The four kinds of change the phase may make (Section 3); a switch that no longer runs is not repaired.
- The full pipeline is F2 in the perceived condition; the given condition is the control.
- The sets per ablation (5.6), each with the core's thirteen navigate cells as the control; A3 (the same plans
  made serially, timing only), A13 (B5 alone) and A14 (the tilt seeds) added to make the list complete; A5
  rerun as configurations; A7 for F2 only; A8 without the second QP iteration; A9's values (10 and 30 stages) and
  F2's horizon left alone; the four-joint profile used as qualified.
- The run matrix file, the probe set of the host transfer check, the rehearsal, one condition per directory.
- Two columns for the outcome: goals reached, and the expected outcome met.
- The missions' tables set B3 and B4 beside F2's and B5 alone's navigate twins.
- The runs of record are packed and backed up before the phase closes.
- The door fix is the alignment step only (a tolerance is a controller setting).
- On the worker set B5 alone runs without the worker policy, and the tables say so.
- One container per stack; 1x by default; the invalid-run rule.
- The statistics of 5.8.
- The closed deferred items of Section 2, and the two viewer overlays beside the optional spec.
- The door missions are changed in this phase, not in the campaign revision.

## 9. Open

- When the Ryzen is ready (the phase pauses until then).

## 10. What the campaign revision's outcome changed here (2026-12-11)

Read: its results ("Task 11", "Task 12", "The freeze"), `corpus_final.json`, the roadmap's decision entry and freeze
row. The stages, the hosts, the seeds, the statistics and the timing protocol stand. Changed:

- **The tag exists:** `pipeline-frozen-2026-12-11` (main d25901a7). The preparation on the Intel starts at the tag;
  the rehearsal no longer waits for anything.
- **The corpus is smaller than assumed:** forty-six cells (core 16, low passes 3, tightness 16, workers 8, unknown
  1, tilted 2), not about sixty. F2 and B5 alone run forty-three, B1 and B2 twenty, B3 and B4 three.
- **F2 and B5 alone do not run the missions** (5.5); B3 and B4 have three cells, two of them beside a navigate
  twin.
- **B1 and B2 do not run the cut-in and the walk-in** (5.4).
- **Four expected outcomes,** so the tables carry "goals reached" and "expected outcome met" (5.5).
- **`parallel_seeds` is decided here, with the rate** (5.3): four candidates in place of two.
- **A2 covers the whole corpus** (Stage 1's runs); A3 becomes timing only; **A14, the tilt seeds,** is new (5.6).
- **The tilt seeds admitted per cell** are reported for every F2 run set (5.5).
- **One condition per directory** (5.1): the statistics tools refuse mixed directories since the revision's reviews.
- **The run matrix** reads `movers_no_yield` from the corpus and builds `plant_campaign.py` invocations per run set
  (5.2). No cell has a goal script or a map error.
- **The reference set** is the tag's five runs, the default of `check_reference_logs.py` (5.2).
- **The probe set** of the host transfer check includes the two tilted cells (5.2).
- The two deferred viewer overlays are no longer named here (user, 2026-12-11).
- The runs of record are packed and backed up (5.9).

## 11. Rulings after the plan (user, 2026-12-11)

- **The Ryzen keeps two boots:** native Linux for the baselines, the final run and the timing; Windows for
  development, the viewer and the demo. No Unity Editor on Linux, no new supported host.
- **The Intel's rehearsal is dropped.** What the Mac can do is done now (the tools, the timing record, the door
  missions' trial, a dry run of a few cells, the whole-branch review); then the phase pauses until the Ryzen is
  ready. The two-seed rehearsal becomes the reference host's first step after its bring-up.
- The fallback "run on the Intel if the Ryzen is late" is gone with it: the phase waits. The user writes the thesis
  during the pause (the chapters that do not need the final tables).
- A consequence: the door missions' trial is a Mac trial. The step is tried again on three seeds on the reference
  host before the final run uses it.

