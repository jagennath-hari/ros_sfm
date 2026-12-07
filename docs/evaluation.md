# Saved plots and surveyed-checkpoint evaluation

`run.sh` generates headless Matplotlib PNG/PDF figures automatically when the
system exits, including Ctrl-C during playback and closing RViz after playback.
The supervisor stops playback, drains inference, exports the final corrected
map, stops the components so their trajectory files finish writing, then renders
the report. Plotting does not require a display or GPU. It does not rerun models.

Results are placed in the run's `plots/` directory:

- `trajectory.png` / `.pdf`: trajectories and surveyed checkpoints when available.
- `checkpoint_errors.png` / `.pdf`: position error versus checkpoint time and its
  empirical cumulative distribution.
- `run_summary.png` / `.pdf`: map/frame/scene counts and measured replay timings.
- `processing_progress.png` / `.pdf`: observed mapping completion notifications.
  Older runs without `performance.csv` explicitly show that these were not recorded.
- `metrics.json`: matching coverage, error statistics, transforms, provenance,
  map revision and the saved run diagnostics.
- `checkpoint_errors.csv`: matched checkpoint IDs, environments, time offsets
  and signed/3D position errors, in metres.
- `ground_truth.csv` and `reference_calibration.yaml`: reference inputs used.

Maps and model assets are preserved if report generation fails; the launcher
reports the error and returns failure rather than silently claiming plots exist.
An interrupted run evaluates only checkpoint visits covered by its exported poses.
Without three non-collinear matches, the report records accuracy as unavailable.

## Reference and measurement

The [official RTK-SLAM evaluation repository](https://github.com/Willyzw/rtk-slam-eval)
is an unmodified submodule at `external/rtk_slam_eval`, pinned to
`f2921a58caf5a87c1f4f73b48c6f2a5e35f92924`. The image bundles its four checkpoint
CSVs and calibration; no ground-truth network download is needed at shutdown.
Checksums verify the reference files. Dataset authors are Wei Zhang, Vincent Ress,
David Skuddis, Uwe Soergel and Norbert Haala, University of Stuttgart. Dataset
attribution and CC BY 4.0 licensing are recorded in the report.

The reference consists of surveyed **base-center positions**, in ETRS89 / UTM zone
32N, with visit timestamps. Construction Hall sequences have 16 checkpoints each;
Stadtgarten 1 has 36 and Stadtgarten 2 has 19. These are sparse position checks,
not a dense reference trajectory, orientation reference or surveyed surface mesh.

The report evaluates the camera trajectory used by the final semantic map and,
when exactly one online RKO-LIO dump is available, the online odometry baseline.
Both are converted to the physical base center using the run's actual static TF
tree and the published IMU-to-base-center offset. Raw IMU and camera positions
are not compared directly against base-center ground truth.

A nearest-time pose is selected within **0.25 seconds**, without extrapolation.
The matched count and actual time offsets are exported. Each estimate receives
one rigid SE(3) alignment with fixed scale 1.0. Comparisons use the same common
checkpoint IDs. This is **SE(3)-aligned checkpoint position error**, not absolute
georeferenced error: the default pipeline operates in a local frame and does not
fuse GNSS. All matched points used in the fit are reported explicitly. The
publisher's evaluator uses a looser 2-second association tolerance, so record the
chosen tolerance when comparing results.

Reported errors include 3D RMSE, median, 95th percentile, maximum, horizontal RMSE
and vertical RMSE. Trajectory accuracy does not establish the accuracy of dense
predicted surfaces or semantic labels. Independent surface scans or suitable
semantic annotations are needed for those measurements. Counts and temporal
agreement remain diagnostics. Replay read/decode overlaps processing, so the
stage durations are not additive.

## Regenerate a report

For a saved run mounted under `/output`:

```bash
./run.sh --no-build -- sfm-plot-results --run /output/run-trial3-20261206T070202Z-686131
```

Use `--output /output/custom-plots` for another report directory, or
`--max-time-difference 0.5` to explicitly change association tolerance. A local
checkout with NumPy, PyYAML and Matplotlib can also run:

```bash
python3 scripts/plot_results.py --run output/run-trial3-20261206T070202Z-686131
```

Matplotlib 3.11.2 and NumPy 1.26.4 are pinned in the runtime image to preserve
Jazzy cv_bridge compatibility. The reference-data submodule is initialized by the
normal build path; `--no-build` reuses the image's bundled reference data.
