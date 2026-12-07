# ros_sfm

A ROS 2 Jazzy demo that builds RGB and semantic maps with a scene graph from
camera and LiDAR data. Maps update when SLAM corrects the trajectory.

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

See [evaluation details](docs/evaluation.md) for what the metrics measure.

BSD-3-Clause. See [LICENSE](LICENSE) and [CITATION.cff](CITATION.cff).
