FROM ubuntu:24.04

ARG BUILD_JOBS=4
ENV LANG=C.UTF-8
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN export DEBIAN_FRONTEND=noninteractive \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential ca-certificates ccache cmake curl git lsb-release \
        pre-commit python-is-python3 python3-setuptools sudo wget \
    && git config --global user.name 'Superbuild' \
    && git config --global user.email 'superbuild@localhost'

WORKDIR /opt/superbuild
COPY . .
RUN export DEBIAN_FRONTEND=noninteractive \
    && cmake -S . -B /opt/build/superbuild \
        -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DCMAKE_INSTALL_PREFIX=/opt/install -DSOURCE_DESTINATION=/opt/src \
        -DBUILD_DESTINATION=/opt/build -DBUILD_PARALLEL_JOBS="${BUILD_JOBS}" \
        -DSUPERBUILD_OVERRIDE_SHELL=bash -DPYTHON_BINDING=OFF \
        -DUSE_MC_RTC_APT_MIRROR=OFF -DWITH_ROS_SUPPORT=ON -DWITH_Kinova=ON \
        -DWITH_SMPLH_PLAYBACK=ON -DWITH_SMPL_NLF=ON -DWITH_SMPL_NLF_CAMERA=OFF \
    && apt-get install -y --no-install-recommends python3-yaml libgl1-mesa-dri \
    && if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then rosdep init; fi

RUN --mount=type=cache,target=/root/.cache/ccache \
    export DEBIAN_FRONTEND=noninteractive \
    && source /opt/ros/jazzy/setup.bash \
    && cmake --build /opt/build/superbuild --target catkin-build-data_ws

RUN --mount=type=cache,target=/root/.cache/ccache \
    export DEBIAN_FRONTEND=noninteractive \
    && source /opt/ros/jazzy/setup.bash \
    && cmake --build /opt/build/superbuild --target install \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /tmp
ENV HOME=/tmp \
    PYTHONPATH=/opt/install/share/smpl_nlf/python
ENTRYPOINT ["/bin/bash", "/opt/superbuild/docker/entrypoint.sh"]
CMD ["smpl-nlf-live", "--help"]
