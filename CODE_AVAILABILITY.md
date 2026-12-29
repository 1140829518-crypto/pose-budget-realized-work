# Code availability — current Robotica V2 and historical V1

## Current submission: Robotica V2

The source accompanying **Realized Workload Evaluation and Stopping-State-Aware Budget Response Analysis for RGB-D SLAM Pose Optimization** is publicly available in **[final_robotica_v2](https://github.com/1140829518-crypto/pose-budget-realized-work/tree/bsrw-robotica-v2.0.0/final_robotica_v2)**, fixed tag **`bsrw-robotica-v2.0.0`**, commit **`6d82e9d1fd454c2dd10f825ee232b7cc950c4aaa`**. Use that directory and version for the current manuscript.

V2 includes the native instrumented runtime, realized-work counters, exact-problem capture and replay, budget-response and stopping-state analysis, offline comparisons, figure scripts, configurations and bilingual instructions. See the [V2 README](https://github.com/1140829518-crypto/pose-budget-realized-work/tree/bsrw-robotica-v2.0.0/final_robotica_v2/README.md), its `SOURCE_IDENTITIES.csv`, `SHA256SUMS` and retained third-party notices. GPLv3 and file-specific licences apply to the V2 derivative runtime; the earlier V1 MIT/CC licence scope is not extended to it.

Public code availability does not imply that RGB-D datasets, vocabulary, model weights or all original run/snapshot records are redistributed. Follow [DATA_AVAILABILITY.md](DATA_AVAILABILITY.md) for the separate data boundary. Source publication does not establish WAIT28 online non-inferiority, which remains **NOT_ESTABLISHED**.

## Historical V1 — a different earlier release

The repository-root `scripts/reproduce_analysis.py`, `data/`, `generated/` and their original licence scope belong to the earlier V1 analysis package for *Realized-Work-Aware Empirical Analysis of Pose Optimization in RGB-D SLAM*. Its 60 short-clip runs and 9,480 invocation records are not the current V2 evidence set.

The original V1 code-availability text is preserved verbatim in [docs/legacy_v1/CODE_AVAILABILITY.md](docs/legacy_v1/CODE_AVAILABILITY.md). Its statements that runtime source was excluded and outside the release scope describe **V1 only**; they do not describe the current V2 source release. The original V1 citation is retained in [docs/CITATION_V1_PRESERVED.cff](docs/CITATION_V1_PRESERVED.cff).

This root documentation clarification is a subsequent main-branch documentation change. It does not move or replace either published fixed tag or alter the frozen V2 implementation.
