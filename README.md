# ros_sfm

A ROS 2 Jazzy demo that builds RGB and semantic maps with a scene graph from
camera and LiDAR data. Maps update when SLAM corrects the trajectory.

![Trial 1 RGB reconstruction in RViz2](assets/trial1_rgb.png)

![Trial 1 semantic feature regions in RViz2](assets/trial1_semantic.gif)

*Trial 1: Construction Hall 2. The recording plays at 6× speed.*

<details>
<summary>Trial 2: Construction Hall 1 — RGB and semantic maps</summary>

**RGB reconstruction**

![Trial 2 RGB reconstruction in RViz2](assets/trial2_rgb.gif)

*The recording plays at 6× speed.*

**Semantic feature regions**

![Trial 2 semantic feature regions in RViz2](assets/trial2_semantic.png)

</details>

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

Trial 1 is Construction Hall 2; trial 2 is Construction Hall 1.

| Metric | Trial 1 | Trial 2 |
| --- | ---: | ---: |
| Final mapping position RMSE | 0.064 m | 0.215 m |
| Online LiDAR odometry position RMSE | 0.053 m | 0.211 m |
| Predicted depth RMSE against LiDAR | 2.959 m | 3.211 m |
| Surface mean Chamfer distance | 0.104 m | 0.115 m |
| Surface F-score at 10 cm | 67.1% | 62.3% |

Position errors use SE(3) alignment against all 16 surveyed checkpoints per trial.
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

<details>
<summary>Trial 2 plots and full results</summary>

**Trajectory** ([PDF](assets/trial2/trajectory.pdf))

![Trial 2 trajectory and surveyed checkpoints](assets/trial2/trajectory.png)

**Checkpoint position errors** ([PDF](assets/trial2/checkpoint_errors.pdf))

![Trial 2 SE(3)-aligned checkpoint position errors](assets/trial2/checkpoint_errors.png)

**Depth agreement** ([PDF](assets/trial2/depth_agreement.pdf))

![Trial 2 predicted depth versus measured LiDAR depth](assets/trial2/depth_agreement.png)

**Surface agreement** ([PDF](assets/trial2/surface_agreement.pdf))

![Trial 2 surface distances and precision, recall and F-score](assets/trial2/surface_agreement.png)

**Mapping summary** ([PDF](assets/trial2/run_summary.pdf))

![Trial 2 map and scene graph diagnostics](assets/trial2/run_summary.png)

**Processing progress** ([PDF](assets/trial2/processing_progress.pdf))

![Trial 2 observed mapping progress](assets/trial2/processing_progress.png)

[Full metrics](assets/trial2/metrics.json) ·
[Checkpoint CSV](assets/trial2/checkpoint_errors.csv) ·
[Depth CSV](assets/trial2/depth_agreement.csv) ·
[Surface CSV](assets/trial2/surface_agreement.csv)

</details>

See [evaluation details](docs/evaluation.md) for what the metrics measure.

BSD-3-Clause. See [LICENSE](LICENSE) and [CITATION.cff](CITATION.cff).

## BibTeX citation

This demo builds on the following projects. Please consider citing their authors
if you use their models or code:

**lidar_slam**

```txt
@misc{sasaki2026lidarslam,
  author    = {Ryohei Sasaki},
  title     = {{lidar_slam}},
  year      = {2026},
  version   = {0.13.0},
  note      = {Computer software, Version 0.13.0},
  url       = {https://github.com/rsasaki0109/lidar_slam}
}
```

**Depth Pro 2**

```txt
@article{DepthPro2:2026:arxiv,
  author    = {Peiyun Hu and Marko Mihajlovic and Lyndon Duong and
               Lahav Lipson and Wei Dong and Ama\"{e}l Delaunoy and
               Stephan R. Richter and Vladlen Koltun},
  title     = {{Depth Pro 2: Sharp and Temporally Consistent Metric Monocular Depth}},
  journal   = {arXiv preprint arXiv:2611.26603},
  year      = {2026},
  url       = {https://arxiv.org/abs/2611.26603}
}
```

**SAM 3**

```txt
@misc{carion2025sam3segmentconcepts,
  author    = {Nicolas Carion and Laura Gustafson and Yuan-Ting Hu and
               Shoubhik Debnath and Ronghang Hu and Didac Suris and
               Chaitanya Ryali and Kalyan Vasudev Alwala and Haitham Khedr and
               Andrew Huang and Jie Lei and Tengyu Ma and Baishan Guo and
               Arpit Kalla and Markus Marks and Joseph Greer and Meng Wang and
               Peize Sun and Roman R{\"a}dle and Triantafyllos Afouras and
               Effrosyni Mavroudi and Katherine Xu and Tsung-Han Wu and
               Yu Zhou and Liliane Momeni and Rishi Hazra and Shuangrui Ding and
               Sagar Vaze and Francois Porcher and Feng Li and Siyuan Li and
               Aishwarya Kamath and Ho Kei Cheng and Piotr Doll{\'a}r and
               Nikhila Ravi and Kate Saenko and Pengchuan Zhang and
               Christoph Feichtenhofer},
  title     = {{SAM 3: Segment Anything with Concepts}},
  year      = {2025},
  eprint    = {2511.16719},
  archivePrefix = {arXiv},
  url       = {https://arxiv.org/abs/2511.16719}
}
```

**SigLIP 2**

```txt
@article{tschannen2025siglip2,
  author    = {Michael Tschannen and Alexey Gritsenko and Xiao Wang and
               Muhammad Ferjad Naeem and Ibrahim Alabdulmohsin and
               Nikhil Parthasarathy and Talfan Evans and Lucas Beyer and
               Ye Xia and Basil Mustafa and Olivier H{\'e}naff and
               Jeremiah Harmsen and Andreas Steiner and Xiaohua Zhai},
  title     = {{SigLIP 2: Multilingual Vision-Language Encoders with Improved Semantic Understanding, Localization, and Dense Features}},
  journal   = {arXiv preprint arXiv:2502.14786},
  year      = {2025},
  url       = {https://arxiv.org/abs/2502.14786}
}
```
