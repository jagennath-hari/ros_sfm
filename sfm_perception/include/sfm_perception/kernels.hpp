#pragma once
#include <cuda_runtime_api.h>
#include <cstdint>
namespace sfm_perception {
void resizeNormalize(const uint8_t *, int, int, float *, int, int, cudaStream_t);
void prepareMasks(const float *, const float *, const float *, int, int, float, float,
                  int, float, uint32_t *, int *, float *, float *, cudaStream_t);
void selectMasks(const uint32_t *, const int *, float *, const float *, int, int, int,
                 float, int *, int *, float *, cudaStream_t);
void paintRegions(const float *, const int *, const float *, int, int, int, int, int,
                  uint16_t *, cudaStream_t);
void regionBounds(const uint16_t *, int, int, int, int *, cudaStream_t);
void regionCrops(const uint8_t *, const uint16_t *, int, int, int, int, int,
               const int *, int, float *, cudaStream_t);
void normalizeFeatures(float *, int, int, cudaStream_t);
}
