# BSRW final Robotica V2 source

Companion code for **Realized Workload Evaluation and Stopping-State-Aware Budget Response Analysis for RGB-D SLAM Pose Optimization**, Jianing Dong and Chunyan Wang. [中文说明](README_ZH.md).

This is the final V2 measurement and stopping-state-aware analysis. It is distinct from the earlier V1 data-only analysis in the parent repository; older commits, the `release/current-experimental-code` branch and their licences are preserved. This directory is not a new LM optimizer, online adaptive controller or localization-improvement method.

## Included implementation

`native/` contains the frozen native production sources actually built for OFF/COUNT_ONLY, instrumented g2o and DBoW2. `capture/` contains the actual snapshot-enabled Optimizer and exact-problem replay; `replay/` contains budget-response, common-objective and boundary-check tools. `analysis/` contains V2 workload arithmetic, fixed-problem/held-out analysis, stopping-state comparisons, information ablation, grouped cost models, WAIT28/natural-variation analysis and original figure generation. `SOURCE_IDENTITIES.csv` records exact source SHA256; only declared build/data-root portability edits are made. Uncompiled research implementations, old manuscripts, dataset images and raw logs are excluded. Inherited type/ABI declarations needed by the native baseline are retained without presenting them as another tested mechanism.

## Build without running a solver

Linux, C++14, OpenCV4.2, Eigen3.3, Pangolin/OpenGL, CMake3.16+ and pthreads are required.

```bash
cmake -S native -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
```

These commands compile only. Executables include `rgbd_tum`, `rgbd_capture`, `exact_problem_replay`, `budget_response`, `common_objective`, and `boundary_tests`. No CMake test automatically executes them. Use the bundled frozen g2o; an arbitrary system g2o does not provide the measured counters or native-stop reference API. Python analysis dependencies are in requirements.txt.

## Exact capture and independent replay

The frozen online driver deliberately retains its security contract: uid/gid998, no supplementary groups/capabilities, no-new-privileges, nondumpable process and a fresh immediate-child output under `/var/lib/bsrw/runs`. Provision that isolated account/output root in a separate environment; do not remove the guard merely to run in an ordinary account. The repository neither changes system users nor provisions a VM automatically. RGB-D input remains unchanged.

`experiments/run_rgbd.py` passes only the allowed original ORB environment controls and lets the native guard create the new run directory. `--capture` enables the original B10 snapshot observer in `rgbd_capture`. Original RGB-D data, vocabulary, association lists and frozen problem records are not distributed. Obtain data from TUM and request supporting snapshots/records from the corresponding author. Snapshots encode their exact double bit patterns, information matrices, kernels, activity, pose and native event records; they are not synthetic replacements.

```bash
python3 experiments/replay_budgets.py --tool build/budget_response \
 --fixtures PRIVATE_EVIDENCE/fixed_problems --output OUTPUT/new_budget_response
```

The wrapper processes each supplied fixture atB1/B3/B5/B10, preserves failures and never retries for a favorable result. Review `configs/observation_contract.json` and the raw CLI usage in each original replay source before running. The release preparation itself did not execute any of these tools.

## Analysis and figures

The frozen scripts under `analysis/<original-stage>/` retain their stage-relative evidence layout. Set `BSRW_EVIDENCE_ROOT` to the author-provided artifacts tree when required; `BSRW_WAIT28_RETURN_DIR` and `BSRW_NATURAL_RETURN_DIR` identify their separate raw-return directories. The comparison figure script reads completed `TABLES/*.csv` beside its original stage folder. The read_work_v2/trajectory_protocol validators are in the measurement-stage scripts. No missing raw input is fabricated or inferred from summary values. Reproducing grouped prediction models is an offline model analysis, not proof of runtime savings; it was not refit during this release preparation.

The final evidence remains24development+16held-out problems,160problem–budget cells,144mechanism replays,31508online rounds and7877POcalls. Six COUNT_ONLY cost runs are a subset of12formal runs. Keep development/held-out and online/replay units separate. BRR/BAR/elasticity, L/I and processing counts use the documented executed-known eligible denominators, with failure/UNKNOWN/zero-denominator handling. Native stops are implemented conditions, not convergence proofs.

**WAIT28 online non-inferiority remains NOT_ESTABLISHED.** Fixed-graph equality and 12 OFF natural-variation runs do not repair it. Prediction MAE reduction is not an observed SLAM runtime speed-up. No new controller, estimator or scientific run is added by this code release.

## Fixed version and licence

Tag `bsrw-robotica-v2.0.0` identifies this final subtree and the preserved parent history. GPLv3 applies to the derivative runtime/new subtree with retained per-file third-party notices. Existing V1 files keep their original file-scoped MIT/CC licences; the new subtree does not relicense them. No dataset, vocabulary, model weight, credentials or original private experiment logs are newly published. Data/supporting records remain available upon reasonable request as stated in the paper.
