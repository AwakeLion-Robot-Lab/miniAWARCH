FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ARG APT_MIRROR=none
ARG CARGO_MIRROR=rsproxy
ARG FLATBUFFERS_VERSION=v25.12.19

RUN if [ "$APT_MIRROR" = "tuna" ]; then \
        for f in /etc/apt/sources.list /etc/apt/sources.list.d/*; do \
            [ -f "$f" ] || continue; \
            sed -i \
                -e 's|^Types:.*|Types: deb|g' \
                -e 's|^deb-src |# deb-src |g' \
                -e 's|http://ports\.ubuntu\.com/ubuntu-ports|http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports|g' \
                -e 's|http://archive\.ubuntu\.com/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' \
                -e 's|http://security\.ubuntu\.com/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' \
                -e 's|http://packages\.ros\.org/ros2/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' \
                -e 's|https://packages\.ros\.org/ros2/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' \
                "$f"; \
        done; \
    elif [ "$APT_MIRROR" = "ustc" ]; then \
        for f in /etc/apt/sources.list /etc/apt/sources.list.d/*; do \
            [ -f "$f" ] || continue; \
            sed -i \
                -e 's|^Types:.*|Types: deb|g' \
                -e 's|^deb-src |# deb-src |g' \
                -e 's|http://ports\.ubuntu\.com/ubuntu-ports|http://mirrors.ustc.edu.cn/ubuntu-ports|g' \
                -e 's|http://archive\.ubuntu\.com/ubuntu|http://mirrors.ustc.edu.cn/ubuntu|g' \
                -e 's|http://security\.ubuntu\.com/ubuntu|http://mirrors.ustc.edu.cn/ubuntu|g' \
                -e 's|http://packages\.ros\.org/ros2/ubuntu|http://mirrors.ustc.edu.cn/ros2/ubuntu|g' \
                -e 's|https://packages\.ros\.org/ros2/ubuntu|http://mirrors.ustc.edu.cn/ros2/ubuntu|g' \
                "$f"; \
        done; \
    fi \
    && apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    clang \
    cmake \
    curl \
    git \
    libclang-dev \
    libzmq3-dev \
    ninja-build \
    pkg-config \
    python3 \
    python3-colcon-common-extensions \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-rmw-fastrtps-cpp \
    util-linux \
    && rm -rf /var/lib/apt/lists/*

# Build FlatBuffers v25.12.19 (matching miniAWARCH and iceoryx2 v0.11.0)
RUN git clone --depth 1 --branch "${FLATBUFFERS_VERSION}" https://github.com/google/flatbuffers.git /opt/flatbuffers-src \
    && cmake -S /opt/flatbuffers-src -B /opt/flatbuffers-build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DFLATBUFFERS_BUILD_TESTS=OFF \
        -DFLATBUFFERS_BUILD_FLATHASH=OFF \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build /opt/flatbuffers-build -j"$(nproc)" \
    && cmake --install /opt/flatbuffers-build \
    && rm -rf /opt/flatbuffers-src /opt/flatbuffers-build \
    && flatc --version

# Install latest stable Rust toolchain (>= 1.90 for iceoryx2 v0.11.0 and HORUS v0.4.1)
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal \
    && mkdir -p /root/.cargo \
    && if [ "$CARGO_MIRROR" = "rsproxy" ]; then \
         printf '[source.crates-io]\nreplace-with = "rsproxy-sparse"\n\n[source.rsproxy-sparse]\nregistry = "sparse+https://rsproxy.cn/index/"\n\n[net]\ngit-fetch-with-cli = true\n' > /root/.cargo/config.toml; \
       elif [ "$CARGO_MIRROR" = "ustc" ]; then \
         printf '[source.crates-io]\nreplace-with = "ustc-sparse"\n\n[source.ustc-sparse]\nregistry = "sparse+https://mirrors.ustc.edu.cn/crates.io-index/"\n\n[net]\ngit-fetch-with-cli = true\n' > /root/.cargo/config.toml; \
       else \
         printf '[net]\ngit-fetch-with-cli = true\n' > /root/.cargo/config.toml; \
       fi \
    && /root/.cargo/bin/rustc --version \
    && /root/.cargo/bin/cargo --version

ENV PATH="/root/.cargo/bin:${PATH}"

WORKDIR /work
