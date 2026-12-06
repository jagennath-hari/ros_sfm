# Multi-view surface fusion and region scene graph

Depth Pro supplies candidate geometry; registered LiDAR supplies measured
geometry. Predicted surfaces need support across views before entering the
published/exported map. Semantic regions then associate on that geometry. No
additional neural model, class list, token or engine conversion is required.

## Depth and surface checks

At the existing CPU/PCL boundary, a bounded three-keyframe history checks depth
using calibrated reprojection and supplied poses. Predictions in previously
observed free space are rejected; points behind previously visible surfaces are
treated as potentially occluded. Prediction boundaries are excluded. A two-pixel
mask-boundary band supplies no semantic evidence. Measured samples remain.

Raw network depth is retained before merging with LiDAR. In 32x32 image tiles
with at least three measured anchors, median prediction residuals gate the
predictions. Measurements remain even when predictions disagree. There is no
global scale fitting. Remaining predicted weights decrease with range, grazing
angle and reprojection/anchor residual. They are heuristic reliability weights,
not calibrated model uncertainty.

Predictions enter a bounded candidate hash. Three consistent camera positions,
separated by at least 0.10 m from previously counted positions, confirm a surface.
Stationary frames and A-B-A revisits cannot manufacture extra confirming views.
Measured surfaces enter immediately. Candidates expire after 30 unseen frames
or 90 frames without promotion. Confirmed surfaces outside the view remain.
Reliable visible free-space contradictions can eventually remove a surface;
occlusion alone does not. Predicted contradictions require keyframes; measured
contradictions can also be checked during stationary maintenance frames.

Within a voxel, measured samples take priority over predicted samples. Predicted
observations can add semantic evidence to a measured surface but cannot move its
geometry. A measured observation can anchor a previously predicted surface.

Local geometry and normals allow matching adjacent voxel cells. Each surface
receives at most one geometry/semantic contribution per processed frame. A 5 m
spatial block index restricts visibility checks to the camera's local range.
The map is still a voxel/surfel point map. With pose correction enabled,
[cached observations are reintegrated after loop closure](RECONSTRUCTION.md),
including depth checks and region association. Voxel size still limits resolution
of nearby thin surfaces.

## Persistent regions and graph

Masks associate using nearby surface overlap, projected mask agreement and embedding
similarity. A feature entry needs three supported voxels. Two separated views
confirm its identity. Embeddings update from novel views; competing assignments
retain bounded evidence. Unconfirmed or low-agreement assignments remain unknown.

Graph nodes hold centroid, axis-aligned bounds, voxel count, observation support
and agreement. They are geometric/feature groups, not guaranteed object instances;
no object names are invented. `near` edges record repeated spatial adjacency.
They do not assert support, containment or functional relations.

Merging requires repeated adjacency, compatible surface normals, feature cosine
>=0.92, and co-assignment to the same mask on three further separated keyframes.
Embedding similarity alone never merges separate objects. The older persistent ID
survives. Maintenance removes unused features, compacts the feature table and
repairs voxel references.

| Field | Meaning |
|---|---|
| `region_id` | Persistent scene-node ID; zero is unknown |
| `feature_id` | One-based row in the current shared feature table |
| `semantic_confidence` | Bounded weighted assignment agreement |
| `depth_source` | Measured/predicted/mixed provenance |

`feature_id` may change on compaction. `region_id` remains stable for surviving
regions. RViz FeatureRegions uses `region_id`, with a fallback for older clouds.

## ROS, RViz and exports

Topics follow the dataset profile's namespace and remappings:

- `sfm/cloud`: the single confirmed map cloud.
- `sfm/scene_graph`: typed `sfm/msg/SceneGraph` snapshots.
- `sfm/scene_graph_markers`: colored centroids and proximity lines.

Enable **Scene graph** in RViz to inspect it. It starts disabled to keep the view
clean. Centroids share their colors with FeatureRegions. The original
`sfm/MapGraph` continues to represent the camera trajectory.

Exports add `scene_graph.json` and `fusion.yaml`. Feature metadata uses schema 6;
keep `map.pcd`, `region_features.f32` and the graph together. `run.json` reports
candidate promotion/expiry, contradictions, merges, feature cleanup, depth-gate
rejections and graph sizes. Pending candidates are not exported as surfaces.

## Configuration

Use `--params <mapper.yaml>` with parameters under
`structure_from_motion.ros__parameters`:

| Parameter | Default |
|---|---:|
| `prediction_confirmation_views` | 3 |
| `semantic_confirmation_views` | 2 |
| `confirmation_baseline` | 0.10 m |
| `max_candidate_voxels` | 200000 |
| `candidate_ttl_frames` | 30 |
| `fusion_maintenance_interval` | 10 |
| `depth_consistency_absolute` | 0.08 m |
| `depth_consistency_relative` | 0.03 |
| `surface_normal_cosine` | 0.8 |
| `minimum_semantic_agreement` | 0.6 |
| `region_merge_cosine` | 0.92 |
| `surface_contradiction_limit` | 3.0 |
| `max_scene_edges` | 200000 |

Existing voxel/feature capacities and association settings still apply. Expect
fewer points during warm-up and unknown/gray regions until the camera supplies
independent support. Full-sequence quality and tuning require inspection on the
target dataset. These gates cannot correct bad calibration or trajectories.
