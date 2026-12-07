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

## Acknowledgments and references

We thank the authors and contributors of the models, mapping software and dataset
that make this demo possible:

- **LiDAR SLAM:** Sasaki, R. (2026). *lidar_slam* (Version 0.13.0)
  [Computer software]. [Repository](https://github.com/rsasaki0109/lidar_slam).
- **LiDAR-inertial odometry:** Malladi, M. V. R., Guadagnino, T., Lobefaro, L.,
  & Stachniss, C. (2026). *A Robust Approach for LiDAR-Inertial Odometry Without
  Sensor-Specific Modeling* (RKO-LIO). [Paper](https://doi.org/10.1109/LRA.2026.3685966)
  · [Code](https://github.com/PRBonn/rko_lio).
- **Automatic segmentation checkpoint:** Zeng, C., et al. (2026).
  *SAM3-LiteText: An Anatomical Study of the SAM3 Text Encoder for Efficient
  Vision-Language Segmentation*. We use the LiteText-S1-16 checkpoint.
  [Paper](https://arxiv.org/abs/2602.12173)
  · [Weights](https://huggingface.co/Simon7108528/EfficientSAM3).
- **Segmentation implementation:** Zeng, C., et al. (2025).
  *EfficientSAM3: Progressive Hierarchical Distillation for Video Concept
  Segmentation from SAM1, 2, and 3*.
  [Paper](https://arxiv.org/abs/2511.15833)
  · [Code](https://github.com/SimonZeng7108/efficientsam3).
- **Underlying segmentation model:** Carion, N., et al. (2025).
  *SAM 3: Segment Anything with Concepts*.
  [Paper](https://arxiv.org/abs/2511.16719)
  · [Code](https://github.com/facebookresearch/sam3).
- **Region and text embeddings:** Tschannen, M., et al. (2025).
  *SigLIP 2: Multilingual Vision-Language Encoders with Improved Semantic
  Understanding, Localization, and Dense Features*. We use the Base patch16-256 model.
  [Paper](https://arxiv.org/abs/2502.14786)
  · [Weights](https://huggingface.co/google/siglip2-base-patch16-256).
- **Dense depth:** Hu, P., et al. (2026).
  *Depth Pro 2: Sharp and Temporally Consistent Metric Monocular Depth*.
  We use the Small model. [Paper](https://arxiv.org/abs/2611.26603)
  · [Code](https://github.com/apple-aiml-research/ml-depth-pro-2).
- **Model foundations:** Vasu, P. K. A., et al. (2024).
  *MobileCLIP: Fast Image-Text Models through Multi-Modal Reinforced Training*
  ([paper](https://arxiv.org/abs/2311.17049)), the text encoder architecture in
  the LiteText checkpoint; and Siméoni, O., et al. (2025). *DINOv3*
  ([paper](https://arxiv.org/abs/2508.10104)), on which Depth Pro 2 builds.
- **Dataset, calibration and surveyed reference:** Zhang, W., Ress, V.,
  Skuddis, D., Soergel, U., & Haala, N. (2025).
  *An RTK-SLAM Dataset for Absolute Accuracy Evaluation in GNSS-Degraded
  Environments*. [Dataset](https://huggingface.co/datasets/Willyzw/rtk-slam-dataset)
  · [Evaluation and reference data](https://github.com/Willyzw/rtk-slam-eval).

We also thank the contributors to [ROS 2](https://docs.ros.org/en/jazzy/),
[RViz2](https://github.com/ros2/rviz), [Cyclone DDS](https://github.com/eclipse-cyclonedds/cyclonedds),
[PCL](https://pointclouds.org/), [CUDA](https://developer.nvidia.com/cuda-toolkit),
[TensorRT](https://developer.nvidia.com/tensorrt), [PyTorch](https://pytorch.org/),
[Transformers](https://github.com/huggingface/transformers),
[OpenCLIP](https://github.com/mlfoundations/open_clip),
[timm](https://github.com/huggingface/pytorch-image-models),
[ONNX](https://onnx.ai/) and [Matplotlib](https://matplotlib.org/).
Upstream code, model weights and datasets retain their respective licenses and notices.
