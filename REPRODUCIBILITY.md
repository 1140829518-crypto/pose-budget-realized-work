# Reproducibility — select the manuscript version first

## Current Robotica V2

For **Realized Workload Evaluation and Stopping-State-Aware Budget Response Analysis for RGB-D SLAM Pose Optimization**, use the fixed source directory [final_robotica_v2 at bsrw-robotica-v2.0.0](https://github.com/1140829518-crypto/pose-budget-realized-work/tree/bsrw-robotica-v2.0.0/final_robotica_v2), commit **`6d82e9d1fd454c2dd10f825ee232b7cc950c4aaa`**. Follow its English or Chinese README for dependencies, native build, capture/replay interfaces, environment contracts and evidence-tree layout. `SOURCE_IDENTITIES.csv` distinguishes frozen source identities from declared path/build portability changes, and `SHA256SUMS` verifies released files.

The V2 native/capture/replay source is supplied. External RGB-D inputs, vocabulary and original fixed-problem/run records are separate inputs; see [DATA_AVAILABILITY.md](DATA_AVAILABILITY.md). A clone without those inputs does not reproduce all paper results. Historical multithreaded trajectories are not promised to be byte-identical in a different runtime environment. The release preparation used static checks; this documentation update runs no SLAM, solver, replay or scientific analysis.

V2 analysis separates 24 development from 16 held-out problems, the 160 problem–budget cells, 144 mechanism replays and online evidence (31,508 rounds; 7,877 pose-optimization calls). Six COUNT_ONLY cost runs belong to the 12 formal runs. WAIT28 online non-inferiority remains **NOT_ESTABLISHED**; fixed-graph agreement and the separate OFF natural-variation diagnostic do not replace that result. Prediction-error reductions are not measured SLAM runtime savings.

## Historical V1 offline reconstruction

The root command `python3 scripts/reproduce_analysis.py` reconstructs **V1 only**, from the repository's older packaged CSV files: 60 short-clip formal runs and 9,480 invocation rows. It is not the current Robotica V2 reproduction entry point. Its MIT analysis code and CC-licensed derived records retain their original scope.

The complete earlier instructions, original commands, dependency versions, output names and interpretation limits are preserved verbatim in [docs/legacy_v1/REPRODUCIBILITY.md](docs/legacy_v1/REPRODUCIBILITY.md). Its statement that an instrumented runtime is not provided applies to that earlier V1 package, not to `final_robotica_v2`.

## Integrity and immutable versions

The root `SHA256SUMS` covers the current main-branch repository files, including this documentation clarification. Each published tag retains its own unchanged tree and manifests. No fixed tag, historical branch, original data file or computational source is moved or overwritten by this clarification. Select the manuscript's fixed tag for source identity; use these root documents to distinguish the releases.
