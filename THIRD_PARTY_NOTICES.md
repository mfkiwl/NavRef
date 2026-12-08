# Third-party notices

NavRef's original code is distributed under the BSD 3-Clause License. Third-party dependencies and any incorporated source code retain their original licenses and copyright notices.

No third-party source code has been incorporated at this initialization stage. The libraries listed below are planned or optional dependencies, not a finalized dependency manifest.

| Dependency | Intended use | Upstream |
| --- | --- | --- |
| Eigen | Linear algebra | https://gitlab.com/libeigen/eigen |
| fmt | Formatting | https://github.com/fmtlib/fmt |
| CLI11 | Command-line interface | https://github.com/CLIUtils/CLI11 |
| yaml-cpp | Configuration | https://github.com/jbeder/yaml-cpp |
| GoogleTest | Unit testing | https://github.com/google/googletest |
| Sophus (optional) | Lie group operations | https://github.com/strasdat/Sophus |
| RTKLIB (reference) | Integer ambiguity resolution | https://github.com/tomojitakasu/RTKLIB |
| Ceres Solver (optional) | Batch optimization | https://github.com/ceres-solver/ceres-solver |
| GTSAM (optional) | Factor graphs | https://github.com/borglab/gtsam |
| NumPy | Analysis | https://github.com/numpy/numpy |
| SciPy | Analysis | https://github.com/scipy/scipy |
| Matplotlib | Visualization | https://github.com/matplotlib/matplotlib |

When adding a dependency, record its pinned version or commit, exact license, and any required notices. Preserve applicable license and copyright statements when distributing third-party code or binaries. For code adapted from an external project, record the source revision and retain its applicable notices in the affected files.

Review the licenses of optional components and transitive dependencies before distribution.
