# Software validation

SUMO-MP is tested at the unit, network and closed-loop simulation levels.
This page summarizes the test scope and representative absolute measurements.

## Automated tests

The self-contained suite exercises effective service and discharge feedback,
short logical-link construction, control windows and signal handovers, vehicle
readers and exact load caching. Run from the source directory:

```sh
python -m pip install ".[vt]"
python -m unittest discover -s tests -v
```

See [unit-test results](unit-tests.txt). These tests use small fixtures and
mock simulator interfaces; a SUMO executable is not required.

## Network coverage

Validation covers a synthetic 5 × 5 network and six real
SUMO network models. The real network models span single intersections,
arterials and larger urban networks.

| Network | Signal controllers | Validation focus |
|---|---:|---|
| Lianyungang (LYG) | 28 | City-scale control, logical links and channelized movements |
| Qinzhou | 45 | City-scale control and variable decision intervals |
| Cologne1 | 1 | Isolated intersection |
| Cologne3 | 3 | Short logical links and soft handovers |
| Ingolstadt7 | 7 | Nontrivial topology and short-lane diagnostics |
| Esslingen5 | 5 | Complex topology and transit weighting |

The Cologne and Ingolstadt scenarios are drawn from the [RESCO benchmark](https://github.com/Pi-Star-Lab/RESCO); Esslingen5 is from [sumoITScontrol](https://github.com/DerKevinRiehl/sumoITScontrol).
The six real network models also supported 18 offline controller checks
using Q-MP and fixed/variable CV-MP, with mock vehicle observations. They
are not 18 dynamic SUMO experiments. Additional network and function checks characterize the implementation; not every scenario was rerun for this release. Model inputs are not bundled. The upstream projects publish their own license terms; consult their repositories before redistributing scenario files. No third-party scenario files or controllers are distributed here.

## Representative closed-loop tests

Two full headless SUMO runs used the release implementation, with seed 1,
full vehicle observation, 7,200 s of scheduled demand and a 9,000 s horizon.
The runs stopped after all scheduled vehicles arrived. The software version
was assigned after the runs; the algorithm implementation is unchanged.

| Metric | LYG: CV-MP | Qinzhou: VT-CV-MP |
|---|---:|---:|
| Signal controllers | 28 | 45 |
| Scheduled vehicles | 13,814 | 26,000 |
| Completed trips | 13,814 | 26,000 |
| Simulated duration (s) | 7,763 | 7,879 |
| Control decisions | 14,504 | 33,465 |
| Phase switches | 12,566 | 24,301 |
| Mean delay (s) | 148.90 | 165.91 |
| Controller wall time (s) | 120.31 | 313.35 |
| Controller time per decision (ms) | 8.29 | 9.36 |
| Total wall time (s) | 444.69 | 735.26 |
| Simulated seconds per wall-clock second | 17.46 | 10.72 |
| Teleport starts | 0 | 0 |
| Colliding-vehicle events | 0 | 0 |

Mean delay is accumulated SUMO time loss plus insertion delay, including
waiting outside the network for any uninserted demand, divided by scheduled
vehicles. Both runs completed all demand.

### Configuration and environment

Both runs used CV-MP pressure, full observation, effective service with discharge
feedback and receiving-space correction, and no separate VT storage interval
constraint. The fixed decision interval was 15 s; VT used a 5–60 s interval
range, 1 s grid, kappa = 1.6 and load cap = 0.9. Yellow and all-red were 3 s
and 1 s, respectively, and equivalent switching/selection loss was 3.5 s.
Arrival and turning windows were 300 s; nominal lane saturation flow was
1,800 veh/h. Simulation step length was 1 s, automatic teleportation and
maximum departure delay were disabled, and vehicle routes were fixed inputs.
Complete explicit controller settings are in [closed_loop.json](closed_loop.json).

Environment: SUMO/TraCI 1.26.0, Python 3.12.7 (Anaconda, 64-bit AMD64),
SciPy 1.18.1, Windows, one worker, one run per case, subscription reader.
CPU model and RAM were not recorded in the benchmark manifest. Controller time is measured around controller updates;
total wall time also includes simulator steps and other overhead. These
measurements characterize the reported runs only; they are not a
performance guarantee. See [closed-loop results](closed_loop.json).

## Validation of v1.0.4

The release passed 87 unit tests and two targeted closed-loop test suites on the 28-intersection Lianyungang network. The suites covered inherited clearance durations, departure-based clearance, overlapping green permissions, G/g priority transitions, rolling VT-MP switching losses and legacy compatibility. Randomized clearance settings included yellow durations of 2-4 s and red-clearance durations of 0-2 s. Each run used a 600 s horizon and a 1 s simulation step. All nine duration combinations were exercised. The final eight-run suite reported no signal-audit mismatches, and all 20 legacy regression comparisons passed. Original benchmark inputs remained unchanged, as verified by SHA256 checks. These tests establish functional correctness for the tested scenarios, not real-world signal safety certification.

## Validation of v1.0.5

The turning-estimation implementation passed 108 unit tests and 3,010 independent
offline arithmetic checks. Verification covered all five supported turning
combinations, historical and instantaneous conditional rows, candidate-phase
physical lane budgets, screened discharge intentions, pressure calculations,
and phase selection. Two targeted 360 s Lianyungang closed-loop runs exercised
fixed CV-MP with full observation and VT-CV-MP with subset observation. The
independent audit reported no errors across 672 and 1,347 decisions,
respectively; the frozen source and original scenario inputs were checked for
integrity. Two additional full Lianyungang runs with seed 1 compared
link-historical and movement-discharge under the same controller settings;
both completed all 13,814 scheduled trips. These runs establish functionality
for the tested configurations; they do not establish universal performance
advantages or real-world safety certification.

## Validation of v1.0.6

The validated algorithm snapshot is commit `fa35937ff2d6e76ece4267df6d2cbe471e8b0589`.
The release changes only the version identifier and documentation/metadata
relative to this snapshot. Final integration tests use SUMO 1.26.0, direct
TraCI, seed 1 and independent source snapshots.

| Scenario | Signal controllers | Runs passed | Checks | Failures |
|---|---:|---:|---:|---:|
| Amsterdam | 3 | 26/26 | 727,105 | 0 |
| Lianyungang | 28 | 17/17 | 741,530 | 0 |
| Qinzhou | 45 | 17/17 | 1,652,042 | 0 |
| 5 × 5 | 25 | 17/17 | 690,398 | 0 |
| Total | 101 | 77/77 | 3,811,075 | 0 |

The 26 Amsterdam runs include eight old/new configuration pairs, eight new
feature combinations and two additional configuration-interface runs. The
three additional networks include 18 old/new pairs and 15 feature runs.
All 28 old/new and interface comparisons passed. These checks cover separate
and approach-aggregated states, target-specific upstream mean weights,
phase-specific movement discharge, transit stop/distance eligibility, and
fixed/variable intervals under full and partial observation. Original source
and input hashes remained unchanged. Legacy comparisons used 600-second
runs, new feature runs used up to 1,800 seconds in Amsterdam and 1,200 seconds
in the other networks. Non-Amsterdam transit demand was a deterministic
synthetic overlay for functional coverage, not calibrated bus operations.
Subset VT tests used sample arrivals; direct TraCI access restrictions were
verified but subscription and libsumo were not tested in this increment.

These are short functional and numerical regression tests, not full-demand
performance comparisons, theoretical stability proofs or safety certification.
See [v1.0.6 integration evidence](v106_integration.json) for the frozen hashes
and aggregate results. No third-party scenario files are redistributed.

## Validation of v1.0.7

The frozen implementation is commit `51b06c16f44a889f4933db698dcad550b16d8c5c`.
Independent offline regression passed 98,678 checks. Twenty short closed-loop
runs on Lianyungang and Amsterdam passed, including eight v1.0.6/v1.0.7
configuration pairs and four targeted interface/eligibility comparisons.
All 12 pairs and 89,495 diagnostic row comparisons matched after normalization
of unordered diagnostic fields. Sixteen additional profiling runs on four
networks completed. Profiling did not motivate any algorithm changes in this
release. These results establish regression parity for the tested configurations,
not universal equivalence, a new performance guarantee or a stability proof.
See [v1.0.7 regression evidence](v107_regression.json).

## Validation of v1.0.8

Tiered subscriptions were validated on Amsterdam and Lianyungang against v1.0.7.
All 181 unit tests passed. Eighteen Amsterdam regression runs and twelve
full-horizon Lianyungang runs matched across 357,617 paired records, including
vehicle states, control decisions and trip outputs as applicable. Dynamic
reader tests in real SUMO verified nine promotions and nine demotions.

Amsterdam (1800 s, three timing repeats) achieved 3.32x and 3.17x overall
median speedups at 20% and 50% private-car observation probabilities,
respectively; direct TypeID queries fell by about 99.7%. Lianyungang
(28 signals, 3600 s, seed 2, one paired run without detailed diagnostics)
measured 3.01x and 2.55x overall speedups at 20% and 50% observation.
The full-observation case showed no measured slowdown; its timing variation
is not attributed to this change. These measurements are case-specific.
See [v1.0.8 regression evidence](v108_regression.json).

## Scope

Validation is for microscopic simulation with right-hand-traffic networks.
Special signal structures, left-hand channelized turns and other simulator
versions require separate verification. These tests are not a certification
of real-world signal safety. See the [user guide](../docs/en/README.md)
for usage and limitations.
