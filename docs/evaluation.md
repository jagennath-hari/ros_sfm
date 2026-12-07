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
- `depth_agreement.png` / `.pdf`: predicted/measured depth density, absolute-error
  distribution, per-frame RMSE, AbsRel, delta1 and valid prediction coverage.
- `surface_agreement.png` / `.pdf`: both directed surface-distance distributions,
  precision/recall/F-score curves, depth-provenance groups and a spatial error plot.
- `metrics.json`: matching coverage, error statistics, transforms, provenance,
  map revision and the saved run diagnostics.
- `checkpoint_errors.csv`: matched checkpoint IDs, environments, time offsets
  and signed/3D position errors, in metres.
- `ground_truth.csv` and `reference_calibration.yaml`: reference inputs used.
- `depth_agreement.csv`: sampled observation filenames/checksums, timestamps,
  support counts, invalid prediction counts and per-frame depth statistics.
- `surface_agreement.csv`: surface scores at each threshold, with sample counts
  and separate measured-only, predicted-only and mixed-depth groups.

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

## Depth and reconstruction sensor agreement

The retained observation journal already contains measured depth/provenance and
the network prediction at measured pixels. The evaluator checks each selected
record's zlib stream and CRC, and evaluates predictions **before** the boundary,
temporal and LiDAR-anchor mapping filters. It uses the separate prediction,
not the merged depth that preserves measured values at those pixels. No models
are rerun and no measurement is removed because its prediction has high error.

Model metric conversion has already replaced invalid/out-of-range predictions
with zero. Those predictions are counted as invalid, rather than assigned zero
error. RMSE, MAE, median/p95 absolute error, signed bias, AbsRel and delta1 are
computed on valid predicted/measured pairs. AbsRel is mean absolute error divided
by measured depth; delta1 is the fraction whose larger depth ratio is below 1.25.
Valid prediction coverage uses all sampled measured pixels in frames that contain
network predictions. Frames without predictions are counted separately. Input
baseline runs without a depth network explicitly mark predicted-depth metrics as
unavailable.

Measured optical-axis depth is back-projected with each cached camera's actual
intrinsics. The resulting reference points are placed using the **final exported
camera poses**, matched within one microsecond. Cached original poses are not
used for this placement, so map and reference follow the same final loop-closure
revision. No additional alignment, ICP or scale fitting is performed.

Surface evaluation uses exact Euclidean nearest-point distances in both
directions. The reported unsquared Chamfer distance is half the sum of the two
mean distances, in metres. Precision is the fraction of sampled map points within
a threshold of the measured reference; recall is the fraction of sampled reference
points within that threshold of the map. F-score is their harmonic mean. Defaults
are **5, 10 and 20 cm**, using `distance <= threshold`. Each provenance group is
also evaluated against the same reference; group recall measures how much that
group alone covers, not whether its geometry is worse than the whole map.

These are **sensor-agreement measurements**, not independent reconstruction
accuracy: the same measured depths and poses participate in fusion. No
observations have been withheld. The sampled reference is sparse and contains
only the projected measurements available in processed camera frames. The map is
cropped to the union of those camera frusta within the depth interval, with a
one-millionth-pixel numerical boundary tolerance and no occlusion filtering.
Consequently, missing reference coverage, repeated visits, occlusions, sampling
and voxel resolution affect the scores. Recall is sampled-reference coverage,
not completeness of the entire physical scene. An independent surface scan is
still required for a reconstruction benchmark.

By default evaluation selects **128 evenly spaced cached frames**, up to **4096
uniformly sampled measured pixels per frame**, and up to **200,000 uniformly
sampled map points** before frustum cropping. It uses seed 0. These limits bound
shutdown work and do not change fusion. `metrics.json` records all budgets,
versions, available/evaluated counts, map/index checksums, depth interval, pose
revision and the lack of independence; the CSV records selected observation
checksums. Missing caches produce explicitly unavailable figures. A corrupt or
inconsistent cache fails reporting instead of silently excluding difficult data.
The depth interval comes from `depth_model.yaml` when available; otherwise the
report explicitly records the evaluator's 0.1-to-30-metre fallback.

## Regenerate a report

For a saved run mounted under `/output`:

```bash
./run.sh --cpu --no-build -- sfm-plot-results --run /output/run-trial3-20261206T070202Z-686131
```

Use `--output /output/custom-plots` for another report directory, or
`--max-time-difference 0.5` to explicitly change association tolerance. A local
checkout with NumPy, SciPy, PyYAML and Matplotlib can also run:

```bash
python3 scripts/plot_results.py --run output/run-trial3-20261206T070202Z-686131
```

For a denser sensor evaluation with the same final exports:

```bash
./run.sh --cpu --no-build -- sfm-plot-results \
  --run /output/run-trial3-20261206T070202Z-686131 \
  --sensor-max-frames 256 --sensor-points-per-frame 4096 \
  --sensor-max-map-points 400000 --sensor-thresholds 0.05 0.1 0.2
```

Compare runs with the same evaluation settings. CLI budgets allow at most
2,000,000 reference samples and 1,000,000 map samples. `--sensor-seed` explicitly
changes the deterministic sampling seed.

Matplotlib 3.11.2, NumPy 1.26.4 and SciPy 1.17.1 are pinned in the runtime image
to preserve Jazzy cv_bridge compatibility. The reference-data submodule is initialized by the
normal build path; `--no-build` reuses the image's bundled reference data.
