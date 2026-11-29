ARG BASE_IMAGE=ubuntu:24.04
ARG ASSET_IMAGE=uavlnq:desktop-assets
FROM ${ASSET_IMAGE} AS assets
FROM ${BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
LABEL org.opencontainers.image.source="https://github.com/Wh02m1/UAVLnQ"
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates dbus gir1.2-gtk-3.0 libasound2t64 libegl1 libgl1 libgl1-mesa-dri \
    libglx-mesa0 libgsl27 libgstreamer1.0-0 libnss3 libopengl0 libpulse0 librsvg2-common libudev1 \
    libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-render-util0 \
    libxcb-xinerama0 libxcb-xinput0 libxcb-xkb1 libxkbcommon-x11-0 libxml2 libzmq5 \
    python3 python3-cairo python3-gi tini \
    && rm -rf /var/lib/apt/lists/*
ENV PATH=/opt/mavproxy/bin:$PATH \
    LD_LIBRARY_PATH=/opt/uavlnq-workspace/ns-3-dev/build/lib \
    UAVLNQ_DATA_DIR=/data \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1
WORKDIR /opt/uavlnq-workspace
COPY --from=assets /opt/uavlnq-workspace/ardupilot/build/sitl/bin/arducopter ./ardupilot/build/sitl/bin/
COPY --from=assets /opt/uavlnq-workspace/ardupilot/Tools/autotest/default_params/copter.parm ./ardupilot/Tools/autotest/default_params/
COPY --from=assets /opt/uavlnq-workspace/ns-3-dev/build/lib/ ./ns-3-dev/build/lib/
COPY --from=assets /opt/uavlnq-workspace/ns-3-dev/build/scratch/3-Leader-Follower-Drone-Mesh/ ./ns-3-dev/build/scratch/3-Leader-Follower-Drone-Mesh/
COPY --from=assets /opt/uavlnq-workspace/ns-3-dev/build/scratch/Multi-Leader-Follower-Drone-Mesh/ ./ns-3-dev/build/scratch/Multi-Leader-Follower-Drone-Mesh/
COPY --from=assets /opt/uavlnq-workspace/QGroundControl/ ./QGroundControl/
COPY --from=assets /opt/uavlnq-workspace/UAVLnQ/.venv/ ./UAVLnQ/.venv/
COPY --from=assets /opt/mavproxy/ /opt/mavproxy/
COPY desktop/runtime/dronekit-python312.pth ./UAVLnQ/.venv/lib/python3.12/site-packages/
COPY desktop/runtime/connect.py desktop/runtime/data_logger.py desktop/runtime/mission_commands.py ./UAVLnQ/
COPY desktop/gui/ ./UAVLnQ/
COPY desktop/window-layout.py ./UAVLnQ/
COPY mission/mission-drone-1.pln ./UAVLnQ/mission/
COPY desktop/tests/ ./UAVLnQ/tests/
COPY desktop/runtime/entrypoint.sh /usr/local/bin/uavlnq-desktop
RUN chmod 0755 /usr/local/bin/uavlnq-desktop && mkdir -m 1777 /data && /usr/local/bin/uavlnq-desktop --check
USER 1000:1000
ENTRYPOINT ["/usr/bin/tini", "--", "/usr/local/bin/uavlnq-desktop"]
