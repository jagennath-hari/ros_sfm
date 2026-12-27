include_guard(GLOBAL)
option(SFM_NATIVE_ARCH "Tune host code for the build CPU; image will require that CPU instruction set" OFF)
option(SFM_ENABLE_IPO "Enable supported Release link-time optimization for C/C++ targets" ON)
option(SFM_CUDA_FAST_MATH "Use approximate CUDA math in image/model preprocessing kernels only" OFF)
if(SFM_ENABLE_IPO)
  include(CheckIPOSupported)
  check_ipo_supported(RESULT SFM_IPO_SUPPORTED OUTPUT SFM_IPO_REASON LANGUAGES CXX)
endif()
function(sfm_optimize target)
  target_compile_options(${target} PRIVATE
    $<$<AND:$<CONFIG:Release>,$<COMPILE_LANG_AND_ID:C,GNU,Clang>>:-O3;-fno-math-errno;-ffp-contract=fast>
    $<$<AND:$<CONFIG:Release>,$<COMPILE_LANG_AND_ID:CXX,GNU,Clang>>:-O3;-fno-math-errno;-ffp-contract=fast>)
  if(SFM_NATIVE_ARCH)
    target_compile_options(${target} PRIVATE
      $<$<COMPILE_LANG_AND_ID:C,GNU,Clang>:-march=native;-mtune=native>
      $<$<COMPILE_LANG_AND_ID:CXX,GNU,Clang>:-march=native;-mtune=native>)
  endif()
  if("CUDA" IN_LIST ARGN)
    target_compile_options(${target} PRIVATE
      $<$<AND:$<CONFIG:Release>,$<COMPILE_LANGUAGE:CUDA>>:-O3;--extra-device-vectorization;-Xptxas=-O3>)
    if(SFM_NATIVE_ARCH)
      target_compile_options(${target} PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-march=native,-mtune=native>)
    endif()
  elseif(SFM_ENABLE_IPO AND SFM_IPO_SUPPORTED)
    set_property(TARGET ${target} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
  endif()
endfunction()
# Keep IEEE finite checks in geometry, depth conversion and inference outputs.
# -Ofast/-ffinite-math-only would silently bypass our NaN/Inf rejection.
