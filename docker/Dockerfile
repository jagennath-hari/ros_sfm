# syntax=docker/dockerfile:1.7
FROM sfm_ros2_devel AS builder
WORKDIR /ws
COPY sfm /ws/src/sfm
COPY sfm_frames /ws/src/sfm_frames
COPY sfm_bringup /ws/src/sfm_bringup
ARG SFM_WITH_TORCH=ON
RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --parallel-workers 1 --cmake-args \
      -DCMAKE_BUILD_TYPE=Release -DSFM_WITH_TORCH=${SFM_WITH_TORCH} -DBUILD_TESTING=ON \
      --no-warn-unused-cli && \
    colcon test --event-handlers console_direct+ && colcon test-result --verbose

FROM sfm_ros2_runtime AS runtime
WORKDIR /ws
COPY --from=builder /ws/install /ws/install
COPY docker/entrypoint.sh /usr/local/bin/sfm-entrypoint
COPY docker/run_system.py /usr/local/bin/sfm-run
RUN chmod +x /usr/local/bin/sfm-entrypoint /usr/local/bin/sfm-run
ENV HOME=/tmp ROS_LOG_DIR=/tmp/ros-logs PYTHONUNBUFFERED=1
USER 1000:1000
STOPSIGNAL SIGINT
ENTRYPOINT ["/usr/local/bin/sfm-entrypoint"]
CMD ["sfm-run", "--output", "/tmp/ros-sfm-run"]
