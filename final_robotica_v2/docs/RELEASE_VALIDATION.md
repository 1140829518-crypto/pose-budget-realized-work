# Release preparation checks

The frozen source origins and original/released SHA256 values are recorded in SOURCE_IDENTITIES.csv. Runtime edits are limited to include-root relocation and declared build/path configuration, not estimator equations, thresholds, matching, kernels or stopping rules. Portable wrappers are separate entry points and do not claim that new multithreaded runs will be byte-identical to historical trajectories.

Static checks: the M3 core dependency closure (67 translation units) and original MASK/BBOX/threshold alternate units passed compiler syntax checks; the BSRW native/capture/replay dependency closure (61 distinct compiler configurations) passed syntax checks and CMake configuration. Python source was parsed without importing or executing it. Compiler warnings inherited from upstream Eigen/API usage were retained. No SLAM process, optimizer, replay, training, scientific fitting or new data collection was run for this publication.

A whole-release scan excluded credentials/private keys, user host paths, binary models, vocabulary, RGB-D/GT files and new original runtime records. Third-party copyright and licence notices are retained. The fixed release includes a SHA256SUMS file; repository commits/tags identify the uploaded files. Supporting data remain subject to the manuscript's actual availability statement.
