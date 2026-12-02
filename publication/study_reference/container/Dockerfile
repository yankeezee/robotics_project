FROM ros:humble-ros-base-jammy@sha256:a18afd4a42ad603579d03b9012385dfeaf2e848423f0a6c41699766e7849c86c AS core_deps
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends build-essential git python3-colcon-common-extensions ros-humble-nav2-behavior-tree ros-humble-behaviortree-cpp ros-humble-tf-transformations && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y --no-install-recommends libboost-dev && rm -rf /var/lib/apt/lists/*
RUN git init /opt/lightsfm && \
    git -C /opt/lightsfm fetch --depth 1 https://github.com/robotics-upo/lightsfm.git b30327cca189af2fb90443a5d0040cceb46d7195 && \
    git -C /opt/lightsfm checkout --detach FETCH_HEAD && \
    make -C /opt/lightsfm install
FROM core_deps AS core
WORKDIR /work
RUN git init src/people && \
    git -C src/people fetch --depth 1 https://github.com/wg-perception/people.git 0ae47f6e0208cedd84d19d066743fdc1d05fcafa && \
    git -C src/people checkout --detach FETCH_HEAD
COPY hunav_sim /work/src/hunav_sim
RUN source /opt/ros/humble/setup.bash && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-up-to hunav_agent_manager --cmake-args -DBUILD_TESTING=OFF --event-handlers console_direct+
FROM core_deps AS webots_system
ENV WEBOTS_HOME=/usr/local/webots
ENV QT_X11_NO_MITSHM=1
ENV LIBGL_ALWAYS_SOFTWARE=1
RUN apt-get update && apt-get install -y --no-install-recommends curl xvfb xauth libgl1-mesa-dri libglx-mesa0 ros-humble-webots-ros2-tiago ros-humble-webots-ros2-control ros-humble-diff-drive-controller ros-humble-joint-state-broadcaster ros-humble-tinyxml2-vendor ros-humble-angles python3-pandas && rm -rf /var/lib/apt/lists/*
RUN --mount=type=bind,from=webots_pkg,source=webots.deb,target=/tmp/webots.deb apt-get update && apt-get install -y --no-install-recommends /tmp/webots.deb && rm -rf /var/lib/apt/lists/*
FROM webots_system AS webots
WORKDIR /work
COPY --from=core /work/install /work/install
COPY hunav_sim /work/src/hunav_sim
COPY wrapper /work/src/wrapper
RUN source /opt/ros/humble/setup.bash && source /work/install/local_setup.bash && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential --packages-select hunav_webots_wrapper hunav_evaluator --cmake-args -DBUILD_TESTING=OFF --event-handlers console_direct+

