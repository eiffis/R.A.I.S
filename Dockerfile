FROM ros:jazzy

SHELL ["/bin/bash", "-c"]

ARG ONNXRUNTIME_VERSION=1.32.0

RUN apt-get update \
    && apt-get install -y --no-install-recommends curl \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL "https://github.com/microsoft/onnxruntime/releases/download/v${ONNXRUNTIME_VERSION}/onnxruntime-linux-x64-${ONNXRUNTIME_VERSION}.tgz" \
    | tar xz -C /opt \
    && mv "/opt/onnxruntime-linux-x64-${ONNXRUNTIME_VERSION}" /opt/onnxruntime

WORKDIR /ws

COPY src/navigation/package.xml src/navigation/package.xml
COPY src/perception/package.xml src/perception/package.xml
RUN apt-get update \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -y \
    && rm -rf /var/lib/apt/lists/*

COPY src src
RUN . /opt/ros/jazzy/setup.bash \
    && colcon build --cmake-args -DONNXRUNTIME_DIR=/opt/onnxruntime

CMD ["bash", "-c", "source /ws/install/setup.bash && ros2 launch navigation explore.launch.py"]

