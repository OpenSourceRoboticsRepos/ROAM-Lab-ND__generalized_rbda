# CLAUDE.md

Guidance for working in this repository. This file and `docker/` were added by a replication; the rest is upstream.

## What this is

`grbda`: C++17 library of rigid-body dynamics for systems with kinematic loops (constraint embedding), the code of
"A Propagation Perspective on Recursive Forward Dynamics for Systems With Kinematic Loops", IEEE TRO 2025
(DOI 10.1109/TRO.2025.3593081). Everything is templated on the scalar (`double`, `float`, `std::complex<double>`,
`casadi::SX`).

## Build and test (upstream way)

    scripts/install_dependencies.sh          # Eigen 3.4, CasADi 3.6.3, MIT forks of urdfdom(_headers), Pinocchio
    mkdir build && cd build && cmake -DBUILD_BENCHMARKS=ON .. && make
    ctest                                    # or ./bin/<test name>
    ./bin/pinocchio_benchmark                # writes Benchmarking/data/*.csv (truncated at every start)

- The MIT forks of urdfdom are required: they parse the URDF+ tags `<loop>`, `<coupling>` and `independent=`.
- `Benchmarking/src/pinocchioBenchmark.cpp` needs more than 6 GB of memory to compile with `-O3`.
- Plots are MATLAB scripts in `Benchmarking/plotting`.

## Architecture

- `include/grbda/Dynamics`, `src/Dynamics`: `TreeModel` is the base; `ClusterTreeModel` runs the constraint-embedding
  ABA/RNEA, `RigidBodyTreeModel` the Lagrange-multiplier solution on the spanning tree, `ReflectedInertiaTreeModel`
  the approximations without rotors or with reflected inertia.
- `ClusterJoints/`: one class per mechanism, plus `GenericJoint` for any URDF+ loop; `LoopConstraint` holds the
  implicit `K qdd = k` and explicit `qdd = G ydd + g` forms.
- `ClusterTreeParsing.cpp`: URDF+ to clusters. `src/Robots`: hand-written robot models.
- `Benchmarking/`: Pinocchio comparison by CasADi instruction counts; `robot-models/`: URDFs of the legged robots.

## Docker (replication)

- `docker/Dockerfile.demo`: Ubuntu 22.04, dependencies pinned (Pinocchio v3.7.0). Usage in its header. It holds three
  versions: the current branch (`/src`), 7e62f3f (`/src_paper`, Figs. 8 and 10) and 3912627 (`/src_fig12`, Fig. 12).
- `docker/demo/run_demo.sh` (default command, about 4 min): Figs. 8, 10, 12, 13 and the independent check; prints
  `[demo] RESULT: PASS|FAIL`. `docker/demo/run_head.sh`: ctest and part of the current benchmark.
- `docker/demo/kkt_check.py`: own numpy dynamics (dense KKT) against states written by `dump_states.cpp`.
- `docker/demo/analyse.py`: tables, comparison with the paper, one figure.
- Known problem of the current branch: `GenericImplicit::runCasadiFcn` (`GenericJoint.cpp:222` and `:271`) converts
  `casadi::SX` arguments to `casadi::DM`, so symbolic functions of systems with implicit loop constraints are NaN.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/roam-lab-nd__generalized_rbda:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/roam-lab-nd__generalized_rbda:demo osrr/roam-lab-nd__generalized_rbda:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
