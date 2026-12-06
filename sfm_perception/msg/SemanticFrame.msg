# Recording representation. Live composed nodes share CUDA storage through a TypeAdapter.
# Region IDs are local to this frame; 0 means uncovered. They are not semantic class IDs.
std_msgs/Header header
uint32 width
uint32 height
uint32 region_count
string embedding_model
uint32 embedding_dim
uint16[] regions
float32[] embeddings
float32[] confidence
