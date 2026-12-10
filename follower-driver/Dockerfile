FROM robotis/open-manipulator:5.1.4
SHELL ["/bin/bash", "-c"]
WORKDIR /root/ros2_ws/src/dynamixel_hardware_interface
COPY register-read.patch /tmp/register-read.patch
RUN set -e -o pipefail && \
    git apply --check /tmp/register-read.patch && git apply /tmp/register-read.patch && \
    source /root/ros2_ws/install/setup.bash && \
    cmake -S . -B /tmp/omx-build -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release && \
    cmake --build /tmp/omx-build --parallel 2 && \
    install -m 755 /tmp/omx-build/libdynamixel_hardware_interface.so \
        "$(readlink -f /root/ros2_ws/install/dynamixel_hardware_interface/lib/libdynamixel_hardware_interface.so)" && \
    rm -r /tmp/omx-build
WORKDIR /root/ros2_ws
