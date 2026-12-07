# Automatic SAM3 regions and SigLIP 2 feature mapping

GPU mode discovers image regions without a semantic class vocabulary. The pinned
public SAM3-LiteText-S1-16 checkpoint includes the original SAM3 vision backbone,
the interactive prompt/mask heads and their feature-pyramid projections. We load
all trainable parameters strictly, including remapped tracker weights. No HF
approval or token is required, and upstream submodules remain unchanged.

## Running

```bash
./run.sh
# Build/verify missing engines without starting ROS or playback:
./run.sh prepare-models --no-build
# Change proposal thresholds or the proposal budget:
./run.sh --semantic-config ./sfm_perception/config/automatic.yaml --no-build
```

The launcher still downloads/verifies the dataset, builds Docker, prepares FP16
assets/engines, launches the composed ROS pipeline and opens RViz when a desktop
is available. `--baseline` retains RGB geometry; `--cpu` selects CPU geometry.
The default GPU dataset demo also runs [Depth Pro 2](DEPTH.md) for dense metric
depth. Use `--depth-source input` to retain the earlier input-depth path.

The first SigLIP 2 run prepares the official Google
`google/siglip2-base-patch16-256` checkpoint at revision
`3f9f96cb90da5dbc758b01813f2f6f1aee24c1ab`. Its public Apache-2.0 weights do not
require a Hugging Face token or approval. The Transformers implementation is used
for export; both image and text inference use TensorRT. We do not run JAX or
`big_vision` in ROS. Compatible cached SAM exports/engines are reused independently.
No SigLIP source submodule is required: the implementation comes from the pinned
Transformers package, and the public checkpoint is downloaded and checksum-verified
by `scripts/siglip2_export.py`. The source submodules provide EfficientSAM3 and
Depth Pro 2. OpenCLIP is not installed; SAM's tokenizer dependencies (`ftfy` and
`regex`) are explicitly declared in `docker/model-requirements.txt`.
Old CLIP engine bundles remain on disk but are excluded from the new cache identity.
Their saved features belong to a different embedding space and cannot be mixed
with SigLIP 2 maps.
Completed ONNX exports are saved before engine compilation. Every engine is
numerically checked against native PyTorch fixtures before becoming reusable.
Subsequent launches reuse compatible engines. Thresholds and proposal-grid size
have separate configuration manifests and do not rebuild the networks. Changing
the architectural `batch_size` affects the bounded decoder/encoder batches.

## Perception

1. Resize/normalize BGR on CUDA and encode each accepted image once.
2. Sample a regular point grid; run the interactive decoder in fixed batches.
   Each point produces three alternative masks, predicted quality and object
   presence. There is no semantic text prompt or class-selection operation.
3. CUDA kernels filter by predicted quality, mask stability (area above +1 divided
   by area above -1 logits), area and object presence. Bit-packed mask IoU and
   deterministic greedy NMS remove duplicate proposals. Region count is bounded.
4. Produce a frame-local uint16 region image, with zero for uncovered pixels.
   Overlaps use the strongest quality-weighted mask probability. This initial
   policy keeps one visible region per pixel; it does not retain a hierarchy.
5. Compute masked bounding-box SigLIP 2 crops with square black padding, CUDA
   bilinear resize to 256x256 and RGB normalization with mean/std 0.5. Encode
   accepted regions in bounded batches, pad the last batch and normalize only
   valid embeddings. Zero accepted regions is a normal, valid result.

`automatic.yaml` controls the proposal grid, region limit, quality/stability/NMS
thresholds and mask-area limits. Mask areas refer to the 288x288 decoder grid.
Automatic proposal quality and end-to-end speed must be inspected on the target
scene; no real-time frame-rate guarantee is made.

## Precision and CUDA ownership

TensorRT 11 networks carry explicit FP16 internal types. Sensitive normalization
and reductions retain FP32; engine image/feature I/O is FP32 and point labels are
int64. The vision adapter emits explicit ONNX Attention, avoiding the inaccurate
primitive attention fusion observed on the RTX A6000. Full ONNX type inference
and checking run before assets are cached. No INT8 conversion is used.

One CUDA stream orders preprocessing, encoder, point-decoder batches, proposal
selection and SigLIP 2. Decoder FPN inputs alias encoder allocations. Candidate mask
outputs and final SigLIP 2 embeddings bind directly to their destination buffers.
Mask packing, stability reductions, selection and IoU use CUDA blocks/threads and
shared-memory reductions with unconditional block barriers.

A three-slot pool and ROS TypeAdapter share device results between composed
perception and mapping components. A CUDA event protects each slot. Input images
currently originate in CPU memory, so uploading RGB is an explicit boundary copy.
A four-byte selected-count transfer schedules valid encoder batches. The existing
CPU/PCL mapper downloads final region IDs, features and confidence; this is not
an entirely GPU-resident mapping pipeline. No per-point embeddings cross DDS.
The serialized `SemanticFrame` is a diagnostic/recording representation.

## Temporal fusion and map storage

The mapper now validates predicted depth, confirms surfaces across separated
views and maintains a persistent region scene graph. See [fusion policy,
configuration and graph exports](../sfm/FUSION.md).

The mapper reduces each frame to one contribution per occupied voxel and uses
integer voxel hashing. RGB and positions are averaged with bounded support.
Automatic image regions associate with existing feature groups using overlapping
3D voxels, a geometry-distance gate and embedding cosine similarity. Defaults require
three overlapping voxels, overlap fraction >=0.25 and cosine >=0.8; mapper
parameters `association_overlap` and `association_cosine` adjust these gates.

Associated regions update shared embedding means with bounded weighted evidence.
Voxels track the winning feature group and one competing group, with bounded
weights and switching hysteresis. Missing/unknown observations preserve existing
semantic evidence. `semantic_confidence` means weighted temporal agreement; it
is not a calibrated class probability. IDs represent associated feature groups,
not guaranteed physical object instances. Pose errors, undersegmentation and
ambiguous objects can still cause association errors.

`max_feature_regions` bounds the shared feature table (default 100000, roughly
307 MB of embedding values). `max_voxels` independently bounds geometry. Capacity
warnings are explicit; unavailable new feature groups remain unknown. PCD rows
reference shared normalized 768-D embeddings instead of embedding all 768 floats
in every point.

## One map topic and RViz

Only `/sfm/cloud` carries the semantic map. Its fields are:

| Field | Meaning |
|---|---|
| `x,y,z,rgb` | Fused geometry and camera color |
| `feature_id` | One-based shared feature-table row; 0 is unknown |
| `region_id` | Persistent surface region ID; 0 is unknown |
| `object_id` | Reconciled object group ID; 0 is unknown |
| `observation_count` | Integrated frames for this voxel |
| `semantic_confidence` | Weighted temporal agreement |
| `query_score` | Cosine to the optional text-query embedding; 0 when unset |
| `label` | Optional legacy classifier ID; 0 in automatic mode |
| `depth_source` | Bitmask: 1 measured, 2 predicted, 3 mixed |
| `depth_confidence` | Mean fusion reliability, independent of semantic agreement |

The RViz Map display supports RGB8, the default `FeatureRegions` transformer for
surface region IDs, `ObjectRegions` for reconciled object colors, or Intensity with a selected scalar field. The mapper
publishes snapshots independently of inference (`cloud_publish_rate`, default
2 Hz), and publishes a final snapshot when saving. The separate LiDAR SLAM map
remains an independent pose-source diagnostic.

The image overlay shows frame-local mask colors, which need not match persistent
map feature colors. It is a proposal diagnostic, not a named-class image.

## Optional text query

While the mapper is running, a second terminal can encode any text using the
already cached public SigLIP 2 TensorRT text engine and update its query parameters:

```bash
./run.sh --no-build -- sfm-query-map --text 'fire extinguisher'
```

The default node is `/sfm/structure_from_motion`; override `--node` for a different
namespace. The query helper checks the live mapper's model identity and dimension,
loads its cached tokenizer and executes the matching FP16 text engine. No
PyTorch model inference runs in this path. Select Intensity / `query_score` in RViz, with bounds -1 and 1. An empty
text clears the query. This updates only text features and cloud scores; no image
network is retrained or rebuilt. Results are retrieval similarities, not object
name discovery or guaranteed detections.

## Saved bundle

- `map.pcd`: all published map fields, including feature IDs and temporal support.
- `region_features.f32`: contiguous normalized FP32 rows, 768 values per feature.
- `object_features.f32`: normalized object prototypes; member surfaces share query scores.
- `features.yaml`: schema 7, encoder identity, dimensions, indexing convention and query embedding.
- `semantic_model.yaml`: checkpoint/source revisions, engine hashes, numerical
  checks, proposal settings and deployment precision.
- `trajectory.tum` and `run.json`: trajectory, frame counts and map statistics.
- `depth_model.yaml`: depth checkpoint, causal export, precision and verification
  when the Depth Pro 2 stage is enabled.
- `scene_graph.json` and `fusion.yaml`: persistent regions, proximity relations
  and the confirmation/association settings used for this run.

Keep the feature table and PCD together. Feature ID 1 addresses table row 0. These
files contain fused feature groups; they replace the previous per-frame feature
archive and voxel-index sidecar.

## CUDA geometry and buffer lifetime

With GPU depth or semantics enabled, the mapper defaults to
`use_cuda_geometry: true`. The same CUDA processor runs during pose-graph
reconstruction, and its temporal history moves with the corrected map.

- `src/cuda/geometry.cuh` holds shared kernel parameters and device helpers.
- `geometry_filter.cu` uses 32x32 anchor tiles with CUB cooperative median sorting,
  32x8 depth blocks with shared-memory halos, surface normals, mask erosion and
  temporal reprojection against three device-resident keyframes.
- `geometry_project.cu` projects accepted pixels into world coordinates and uses
  CUB stable selection to retain point/region/normal order. It also generates
  the optional frame-region overlay on the GPU.
- `src/geometry.cpp` owns reusable device buffers, stream/event dependencies and
  two bounded pinned host outputs. Live depth and mask buffers are consumed
  directly. Cached replay uploads its stored raw observations.

Filtered geometry and the raw observations needed for correction/export cross
into CPU memory together using asynchronous pinned transfers. CPU voxel/object
fusion, lossless journal compression and ROS export run after the adapted model
frames have been released. Only one prepared host observation may wait for
fusion; save and pose-correction requests drain it before proceeding.

The global voxel map, feature/object graph and PCL serialization still run on
the CPU. This is not an entirely zero-copy system: camera input and final
CPU map/archive/export boundaries still require transfers. Releasing model
buffers earlier reduces pool pressure; it does not guarantee every frame can
be processed when playback exceeds inference or map-fusion throughput.

For comparisons, set the mapper parameter `use_cuda_geometry: false` at launch
while retaining the TensorRT models. `run.json` records
`cuda_geometry_enabled`, and `fusion.yaml` records the selected parameter.
