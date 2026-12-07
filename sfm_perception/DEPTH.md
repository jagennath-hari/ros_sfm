# Depth Pro 2 with TensorRT FP16

The GPU Construction Hall demo uses Apple Depth Pro 2 Small (`depthpro2-s`), a
four-frame causal history and the calibrated 800x600 rectified camera image.
Its weights and upstream source are pinned; no upstream files are modified.
Small has 24M parameters and a 97 MB checkpoint; Base has 97M parameters and a
386 MB checkpoint. Both variants are supported. Set `model: depthpro2-b` in a
custom depth YAML to select Base with `--depth-config`; each model has its own
cached weights, ONNX assets and engine. The field-of-view network is not loaded:
`CameraInfo.P[0]` supplies horizontal focal length in pixels.

```bash
./run.sh
./run.sh prepare-models --no-build
# Compare against the earlier sparse/registered input-depth pipeline:
./run.sh --depth-source input --no-build
# Dense geometry without SAM3/SigLIP 2:
./run.sh --baseline --depth-source depthpro2 --no-build
# Override resolution, history, range and reliability:
./run.sh --depth-config ./sfm_perception/config/depth.yaml --no-build
```

`auto` selects Depth Pro 2 for the default GPU dataset demo. Prepared RGB-D bags,
CPU runs and geometry baselines keep their input depth unless explicitly
requested. RGB-only sources can use `use_sparse_reference: false` in the depth
configuration; calibrated CameraInfo and odometry are still required for mapping.
For standalone launch, provide `depth_bundle:=<prepared bundle path>`; the dataset
profile routes RGB, CameraInfo, optional reference depth and the internal GPU topic.

## Temporal export

Our adapter uses the upstream `demo/export/stream.py` causal step. Cache tensors
are explicit input/output bindings rather than Python mutations hidden by export.
There is no future-frame buffering. Empty history slots are masked; filled slots
contain actual preceding processed frames. The export is checked against native
`KVCache` inference through warm-up, full history and eviction. Projections and
convolutions use FP16. Attention arithmetic, residuals, normalization, reductions
and the inverse-depth head retain FP32; TF32 is disabled. Explicit FP32 attention
avoids the accuracy loss observed with TensorRT fused half attention on the Base
checkpoint; both supported sizes use this precision policy. No INT8 or BF16
conversion is used.

The immutable Apple checkpoint URL is downloaded anonymously, verified against a
pinned SHA-256 and cached. ONNX conversion is fully type-checked and saved before
TensorRT compilation. Engine verification feeds its own previous cache outputs
into subsequent frames and compares inverse depth against native PyTorch on a
natural image with exposure changes and an abrupt mirrored view after warm-up.
Completed engines can start without the original checkpoint or ONNX files.
Architecture settings (model/resolution/window) have separate identities from
runtime range and weight settings. Existing SAM3/SigLIP 2 engines are unaffected.

## Units, provenance and fusion

The network outputs focal-normalized inverse depth, not meters. A CUDA kernel
converts it using the original image width and calibrated focal length:

```
depth_m = fx_px / (image_width * inverse_depth)
```

The preprocessing preserves the exported input resolution and only performs the
upstream bottom/right replicated padding to a multiple of 32. There is no extra
resize that silently changes focal length. Prepare another resolution for another
camera. The source image must already be undistorted/rectified.

When enabled, an aligned input depth image supplies measured samples. Valid
measured depths are retained exactly. Predictions fill remaining pixels only
inside the configured depth range. Zero/negative/non-finite predictions and
out-of-range values are rejected. No global scale fitting against LiDAR is applied.
This lets independent depth comparisons expose scale errors rather than hide them.

The map cloud adds:

| Field | Meaning |
|---|---|
| `depth_source` | Bitmask: 1 measured, 2 predicted, 3 mixed over time |
| `depth_confidence` | Fusion reliability weight, averaged over observations |

Measured samples have weight 1; predictions default to 0.25. This is a configurable
policy weight, not calibrated model uncertainty. Geometry and semantic evidence
use these weights, and still reduce to one contribution per voxel per frame.
Do not treat completed surfaces as independently measured ground truth.

## ROS and CUDA ownership

`sfm_perception::DepthPro` runs in the same component container as SAM3/SigLIP 2 and the
mapper. The live DepthFrame TypeAdapter carries shared CUDA storage, the original
RGB message and calibrated CameraInfo. Its serialized Image representation is a
32FC1 diagnostic view on the profile's `depth_gpu` topic (`/depth/gpu` in the
default demo).

The default RViz layout automatically enables **Dense depth** when GPU depth is
active and routes it through the dataset profile. It displays 32FC1 metric depth
with a fixed 0–30 m grayscale range, adjustable in the display properties. This
is the dense input with measured samples retained, before mapper consistency
filtering and surface confirmation. Input-depth/CPU runs leave the display off.
The existing FeatureRegions cloud display is unchanged.

RGB is uploaded once by the depth stage. Segmentation waits on its CUDA event
and reads the same device BGR allocation. Each network has an ordered CUDA stream
and a bounded three-slot result pool. Temporal cache inputs and outputs use
separate allocations and swap after enqueue. History resets on non-increasing
timestamps, a configured time gap, camera-frame changes or changed calibration.

The CPU/PCL mapper downloads final depth, raw predicted depth, reliability,
provenance and region results at its existing CPU boundary. Raw predictions
support independent local LiDAR-residual checks. The mapper applies
[multi-view validation and surface confirmation](../sfm/FUSION.md) before
publishing predicted geometry. This is not a completely GPU-resident map.
Optional external Image subscribers also trigger diagnostic serialization.
At shutdown, depth inference stops and drains before segmentation and map export.

`depth_model.yaml` is saved with the map and records weights, source revision,
window, input dimensions, precision and numerical verification. Apple supplies
weights under `LICENSE_MODEL` for research purposes; that license is preserved
in the source tree and prepared bundle. See the upstream license for its terms.

## Validation

Native causal-adapter relative L2 errors were below 5e-7 over five stream steps.
The default Small mixed FP16 engine on an RTX A6000 passed five natural-image
stream steps, including warm-up and eviction, with inverse-depth relative L2
below 0.25% and 95th-percentile relative error below 0.45%.
The Base mixed FP16 engine on an RTX A6000 passed five natural-image stream steps
with inverse-depth relative L2 below 0.3% and 95th-percentile relative error below
0.4%. A separate five-frame dataset-image check, including an abrupt scene change,
stayed below 0.2% relative L2 and 2% at the 95th percentile. These compare numerical
deployment outputs with the native model; they do not measure distance accuracy
against ground truth. Real-scene accuracy and full-pipeline latency must also be
checked on the target sequence. Held-out LiDAR samples should be excluded from
measured-depth fusion when evaluating the prediction itself.
