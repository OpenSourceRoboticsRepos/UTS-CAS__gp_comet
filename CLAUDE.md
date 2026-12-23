# CLAUDE.md

## What this is

GP-COMET (Le Gentil, Alzugaray, Vidal-Calleja, "Continuous-Time Gaussian Process Motion-Compensation for Event-vision
Pattern Tracking with Distance Fields", ICRA 2023, arXiv 2303.02672). Given seeds (id, t, x, y) and an event stream, it
tracks patterns with events only: (1) batches of 1250 events are motion-compensated with a continuous-time SE(2) GP
trajectory by minimising `1' K^-1 1` (BFGS), (2) the batch is registered with a homography to the previous batch and to a
skeleton template, using a GP distance field `-log(occupancy)` (Levenberg-Marquardt, Cauchy loss).

## Layout

- `app/src/egp_demo.cpp` - the program `gp_comet -c config.yaml`: event reader + `Se2GpFrontEnd`.
- `library/src/event_gp/se2_frontend.cpp` - tracks: event association, SE(2) step, homographies, template, stop tests.
- `library/src/event_gp/cost_functions.cpp` - SE(2) cost (`CostFunctionSe2FrontEnd`), its lumped-matrix approximation
  (`CostFunctionSe2ApproxFrontEnd`, added on 29/05/2023, after the paper) and the homography residuals.
- `library/src/common/gp_state_manager.cpp` - inducing values of the trajectory; `sensor_input/event_reader.cpp` -
  text events, undistorted with `calib.txt`.
- `external_library/` - cilantro (its visualizer needs Pangolin), gnuplot-iostream. `data/sample_data.zip` - 4 s of poster_6dof
  with 5 seeds. `other_utils/visualise_track.py` - plot of one track.

## Build / run (upstream)

```bash
mkdir build && cd build && cmake .. && make -j4
unzip ../data/sample_data.zip -d ../data && ./app/gp_comet -c ../config.yaml
```

`config.yaml` has the parameters of the paper except `downsample` (remove the line for the paper's setting).
`tracker_type`: `se2_only` (Ours-SE(2)), `homography_frame` (Ours-B2B), `homography_template` (Ours).

## Docker (replication)

- `Dockerfile` (Ubuntu 20.04, Ceres 1.14, OpenCV 4.2, Pangolin 0.6) builds `/opt/gp_comet` (this checkout),
  `/opt/gp_comet_paper` (8ecc8c5, before the preprocessing), `/opt/gp_comet_fast` (8ecc8c5 + `docker/speedup.patch`) and
  `/opt/haste` (baseline). `-march=native` is upstream's default: `--build-arg NATIVE=OFF` for a portable image.
- `docker/run_demo.sh` (default CMD) + `check_demo.py`: bundled sample; prints `[demo] RESULT: PASS|FAIL`.
- `docker/speedup.patch`: same cost, gradient and residuals (`check_cost.sh`: equal to about 1e-14 relative), band
  Cholesky and one-pass gradient; `check_speedup.sh` compares tracks and times.
- `docker/run_benchmark.sh <sequence> <method>`: `prepare_sequence.py` (first 25 s of a .zip or .bag), `make_seeds.py`,
  `slice_events.py`, then the tracker; `evaluate.py`: KLT-based metric of Fig. 5. `fetch_data.sh` downloads the sequences.
