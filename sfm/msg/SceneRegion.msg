# Persistent geometric/feature region, without a fixed class vocabulary.
uint32 region_id
uint32 object_id
# One-based row in the matching feature-table snapshot; can change on compaction.
uint32 feature_id
geometry_msgs/Point centroid
geometry_msgs/Point minimum
geometry_msgs/Point maximum
uint32 voxel_count
uint32 observations
float32 semantic_agreement
float32 depth_weight
