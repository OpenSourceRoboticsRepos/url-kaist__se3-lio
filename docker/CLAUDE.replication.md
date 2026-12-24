# Notes for working in this repository

Guidance for working in this repository (added for a replication; not written by the authors).

## What it is

SE(3)-LIO (ICRA 2026, arXiv 2603.16118): LiDAR-inertial odometry. The IMU is propagated on the
SE(3) manifold with a body-frame velocity, the scan is deskewed with a per-point covariance
(UAMC, uncertainty-aware motion compensation), and an iterated update registers it to a
probabilistic voxel map adapted from HKU-MARS VoxelMap.

## Layout

- `cpp/se3_lio/` ROS-free core. `core/state_predict.cpp` propagation, deskewing and point
  covariance; `core/state_update.cpp` iterated update; `core/map_management.cpp` and
  `core/temporary/voxel_map_util.*` voxel map; `pipeline/SE3_LIO.cpp` one step per scan.
  Eigen and Sophus are fetched by CMake (network needed at build time).
- `python/` pybind11 package `se3-lio`; command line `se3_lio_pipeline` (`se3_lio/tools/cmd.py`)
  reads a ROS 1 bag with `rosbags` and writes a TUM file.
- `python/benchmark/` parameter sweeps (`run.py`, `score.py`); `datasets/*.yaml` lists sequences,
  most with a `max_frames` limit. `evaluate.py` compares IMU and ground-truth positions directly.
- `config/*.yaml` one parameter file per dataset, shared by the nodes and the command line.
- `ros/ros1`, `ros/ros2` nodes; `docker/{python,ros1,ros2}` the authors' images.

## Build and run

```bash
pip install --no-build-isolation ./python/      # needs scikit-build-core, pybind11, cmake, g++
pytest python/tests
se3_lio_pipeline <bag> --config config/ntu.yaml --output results/
```

The voxel map uses 8 OpenMP threads (`MP_PROC_NUM`) unless `SE3_LIO_OMP_THREADS` is set (v0.2.0 on).

## Versions

- `v0.1.0` (June 2026): first release; 18 error states, configuration in `pipelines/ros1/config/`.
- `v0.2.0` (July 2026): parameters retuned by sweeps, sliding local map.
- `main`: gravity on the S2 manifold (17 error states), streaming bag reader.

## Replication demo (Docker)

`docker/Dockerfile.demo` installs v0.1.0 (PyPI) and this checkout in two virtual environments.
`docker/demo/fetch_data.py` fetches complete NTU VIRAL sequences (LiDAR and IMU topics),
`docker/demo/run_demo.py` runs both versions offline, `docker/demo/evaluate_ate.py` computes the
ATE with and without the 0.4 m IMU-to-prism lever arm. Usage is in the Dockerfile header.
