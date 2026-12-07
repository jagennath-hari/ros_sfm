# ros_sfm

A ROS 2 Jazzy demo that builds RGB and semantic maps with a scene graph from
camera and LiDAR data. Maps update when SLAM corrects the trajectory.

![Trial 1 RGB reconstruction in RViz2](assets/trial1_rgb.png)

![Trial 1 semantic feature regions in RViz2](assets/trial1_semantic.gif)

*Trial 1: Construction Hall 2. The recording plays at 6× speed.*

## Requirements

A Linux machine with an NVIDIA GPU, a compatible driver, Docker with Buildx,
and the NVIDIA Container Toolkit. For RViz2, use a local X11/XWayland desktop
with `xauth` installed. See the [one-time host setup](docker/README.md#first-run-prerequisites).

No host ROS installation or Hugging Face account is required.

## Run

From the repository directory:

```bash
./run.sh
```

The script handles Docker builds, dataset/model downloads and startup.
Later runs reuse cached downloads and compatible model engines.
RViz2 opens automatically on a local desktop.

## Trials

The default is `trial1`. Select a recording with:

| Command | Dataset |
| --- | --- |
| `./run.sh trial1` | Construction Hall 2 |
| `./run.sh trial2` | Construction Hall 1 |
| `./run.sh trial3` | Stadtgarten 2 |
| `./run.sh trial4` | Stadtgarten 1 |

Only the selected recording downloads.

## Results

Close RViz2 or press Ctrl-C to finish. Maps, scene graphs, trajectories and
Matplotlib metric plots are saved under `output/`.

Trial 1 results:

| Metric | Value |
| --- | ---: |
| Final mapping position RMSE | 0.064 m |
| Online LiDAR odometry position RMSE | 0.053 m |
| Predicted depth RMSE against LiDAR | 2.959 m |
| Surface mean Chamfer distance | 0.104 m |
| Surface F-score at 10 cm | 67.1% |

Position errors use SE(3) alignment against all 16 surveyed checkpoints.
Depth and surface scores measure sampled LiDAR agreement, not independent
reconstruction accuracy.

<details>
<summary>Trial 1 plots and full results</summary>

**Trajectory** ([PDF](assets/trial1/trajectory.pdf))

![Trial 1 trajectory and surveyed checkpoints](assets/trial1/trajectory.png)

**Checkpoint position errors** ([PDF](assets/trial1/checkpoint_errors.pdf))

![Trial 1 SE(3)-aligned checkpoint position errors](assets/trial1/checkpoint_errors.png)

**Depth agreement** ([PDF](assets/trial1/depth_agreement.pdf))

![Trial 1 predicted depth versus measured LiDAR depth](assets/trial1/depth_agreement.png)

**Surface agreement** ([PDF](assets/trial1/surface_agreement.pdf))

![Trial 1 surface distances and precision, recall and F-score](assets/trial1/surface_agreement.png)

**Mapping summary** ([PDF](assets/trial1/run_summary.pdf))

![Trial 1 map and scene graph diagnostics](assets/trial1/run_summary.png)

**Processing progress** ([PDF](assets/trial1/processing_progress.pdf))

![Trial 1 observed mapping progress](assets/trial1/processing_progress.png)

[Full metrics](assets/trial1/metrics.json) ·
[Checkpoint CSV](assets/trial1/checkpoint_errors.csv) ·
[Depth CSV](assets/trial1/depth_agreement.csv) ·
[Surface CSV](assets/trial1/surface_agreement.csv)

</details>

See [evaluation details](docs/evaluation.md) for what the metrics measure.

BSD-3-Clause. See [LICENSE](LICENSE) and [CITATION.cff](CITATION.cff).
