# Third-party notices

NavRef's original code is distributed under the BSD 3-Clause License. Third-party dependencies and any incorporated source code retain their original licenses and copyright notices.

Phase 0 fetches the following pinned release tags or commit SHAs at configure time; no third-party source is vendored in this repository. The remaining dependencies are planned or optional. Verify upstream notices and transitive dependencies before redistribution.

| Dependency | Release tag | License (upstream) |
| --- | --- | --- |
| Eigen | 3.4.0 | MPL-2.0 (MPL-only mode enabled) |
| fmt | 11.1.4 | MIT |
| CLI11 | v2.5.0 | BSD-3-Clause |
| yaml-cpp | 0.8.0 | MIT |
| GoogleTest | v1.16.0 | BSD-3-Clause |
| nlohmann/json | v3.11.3 (9cca280a4d0ccf0c08f47a99aa71d1b0e52f8d03) | MIT |
| PicoSHA2 | v1.0.1 (161cb3fc4170fa7a3eca9e582cebd27cc4d1fe29) | MIT |

| Dependency | Intended use | Upstream |
| --- | --- | --- |
| Eigen | Linear algebra | https://gitlab.com/libeigen/eigen |
| fmt | Formatting | https://github.com/fmtlib/fmt |
| CLI11 | Command-line interface | https://github.com/CLIUtils/CLI11 |
| yaml-cpp | Configuration | https://github.com/jbeder/yaml-cpp |
| GoogleTest | Unit testing | https://github.com/google/googletest |
| nlohmann/json | Structured experiment metadata | https://github.com/nlohmann/json |
| PicoSHA2 | Streaming SHA-256 input identification | https://github.com/okdshin/PicoSHA2 |
| Sophus (optional) | Lie group operations | https://github.com/strasdat/Sophus |
| RTKLIB (reference) | Integer ambiguity resolution | https://github.com/tomojitakasu/RTKLIB |
| Ceres Solver (optional) | Batch optimization | https://github.com/ceres-solver/ceres-solver |
| GTSAM (optional) | Factor graphs | https://github.com/borglab/gtsam |
| NumPy | Analysis | https://github.com/numpy/numpy |
| SciPy | Analysis | https://github.com/scipy/scipy |
| Matplotlib | Visualization | https://github.com/matplotlib/matplotlib |

When adding a dependency, record its pinned version or commit, exact license, and any required notices. Preserve applicable license and copyright statements when distributing third-party code or binaries. For code adapted from an external project, record the source revision and retain its applicable notices in the affected files.

Review the licenses of optional components and transitive dependencies before distribution.
