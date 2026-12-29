# Data availability — separate V2 and V1 evidence

## Current Robotica V2

For **Realized Workload Evaluation and Stopping-State-Aware Budget Response Analysis for RGB-D SLAM Pose Optimization**, the experimental data and supporting records underlying the findings are available from the corresponding author upon reasonable request. The source code and analysis scripts are public at [final_robotica_v2, tag bsrw-robotica-v2.0.0](https://github.com/1140829518-crypto/pose-budget-realized-work/tree/bsrw-robotica-v2.0.0/final_robotica_v2); this does **not** assert that all original experimental data are public.

The V2 evidence distinguishes 24 development and 16 held-out fixed problems, 160 problem–budget cells, 144 mechanism replays, 31,508 online round records and 7,877 pose-optimization calls. These are different units, not interchangeable sample counts. The six COUNT_ONLY cost runs are a subset of 12 formal runs; the separate 12 OFF natural-variation runs are not extra formal runs. Do not substitute the older V1 CSVs for these supporting records.

No new original RGB/depth images, ground-truth files, association lists, vocabulary, weights or private runtime/snapshot records are distributed by this code release. Obtain public source datasets from their maintainers under their own terms, including [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset). Availability of particular supporting records remains subject to the underlying licences and the corresponding author's actual provision.

## Historical V1 data already in this repository

Root `data/formal/`, `data/diagnostic/`, `generated/`, `PROVENANCE.csv` and the associated V1 tables describe the earlier data-analysis release: 60 short-clip formal runs and 9,480 pose-optimization invocation records. They retain their original file-scoped CC BY 4.0/MIT arrangements in `LICENSE_SCOPE.md`; those grants do not automatically cover the V2 runtime or records supplied separately.

The original V1 data-availability statement is preserved verbatim in [docs/legacy_v1/DATA_AVAILABILITY.md](docs/legacy_v1/DATA_AVAILABILITY.md). V1 and V2 counts, paper titles and input records must not be pooled. No publication or archive DOI is invented here.
