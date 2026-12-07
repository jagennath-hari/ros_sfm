# syntax=docker/dockerfile:1.7
FROM sfm_slam_devel AS builder
WORKDIR /ws
RUN dpkg-query -W -f='${Status}' libdeflate-dev 2>/dev/null | grep -q 'install ok installed' || \
    (apt-get update && apt-get install -y --no-install-recommends libdeflate-dev && rm -rf /var/lib/apt/lists/*)
COPY cmake /ws/src/cmake
COPY sfm /ws/src/sfm
COPY sfm_frames /ws/src/sfm_frames
COPY sfm_bringup /ws/src/sfm_bringup
COPY sfm_adapters /ws/src/sfm_adapters
COPY sfm_perception /ws/src/sfm_perception
ARG SFM_WITH_TORCH=ON
ARG SFM_WITH_TENSORRT=ON
ENV SFM_WITH_TENSORRT=${SFM_WITH_TENSORRT}
ARG SFM_BUILD_TESTING=OFF
ARG BUILD_JOBS=auto
ARG SFM_NATIVE_ARCH=OFF
ARG SFM_ENABLE_IPO=ON
ARG SFM_CUDA_FAST_MATH=OFF
RUN source /opt/ros/jazzy/setup.bash && source /opt/lidar_slam/setup.bash && \
    if [ "$SFM_WITH_TENSORRT" != ON ]; then touch /ws/src/sfm_perception/COLCON_IGNORE; fi && \
    sfm-build --cmake-args \
      -DCMAKE_BUILD_TYPE=Release -DSFM_WITH_TORCH=${SFM_WITH_TORCH} -DSFM_WITH_TENSORRT=${SFM_WITH_TENSORRT} -DBUILD_TESTING=${SFM_BUILD_TESTING} \
      -DSFM_NATIVE_ARCH=${SFM_NATIVE_ARCH} -DSFM_ENABLE_IPO=${SFM_ENABLE_IPO} -DSFM_CUDA_FAST_MATH=${SFM_CUDA_FAST_MATH} \
      --no-warn-unused-cli && \
    if [ "$SFM_BUILD_TESTING" = ON ]; then colcon test --event-handlers console_direct+ && colcon test-result --verbose; fi

FROM sfm_models_runtime AS runtime
RUN dpkg-query -W -f='${Status}' libdeflate0 2>/dev/null | grep -q 'install ok installed' || \
    (apt-get update && apt-get install -y --no-install-recommends libdeflate0 && rm -rf /var/lib/apt/lists/*)
COPY docker/runtime-requirements.txt /tmp/runtime-requirements.txt
RUN pip install --no-cache-dir -r /tmp/runtime-requirements.txt && rm /tmp/runtime-requirements.txt
COPY external/rtk_slam_eval/ground_truth /opt/sfm-reference/rtk-slam/ground_truth
COPY external/rtk_slam_eval/calib /opt/sfm-reference/rtk-slam/calib
COPY --chmod=755 scripts/plot_results.py /usr/local/bin/sfm-plot-results
COPY scripts/reconstruction_metrics.py /usr/local/bin/reconstruction_metrics.py
WORKDIR /ws
COPY --from=builder /ws/install /ws/install
COPY docker/entrypoint.sh /usr/local/bin/sfm-entrypoint
COPY docker/run_system.py /usr/local/bin/sfm-run
RUN chmod +x /usr/local/bin/sfm-entrypoint /usr/local/bin/sfm-run
ENV HOME=/tmp ROS_LOG_DIR=/tmp/ros-logs PYTHONUNBUFFERED=1 NVIDIA_DRIVER_CAPABILITIES=all
USER 1000:1000
STOPSIGNAL SIGINT
ENTRYPOINT ["/usr/local/bin/sfm-entrypoint"]
CMD ["sfm-run", "--output", "/tmp/ros-sfm-run"]
