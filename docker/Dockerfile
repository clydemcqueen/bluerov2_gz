FROM ubuntu:24.04 AS base

ARG USERNAME=bluerov2
ARG USER_UID=1000
ARG USER_GID=$USER_UID
ARG RENDER_GID=992
ARG DEBIAN_FRONTEND=noninteractive
ARG ARDUPILOT_GAZEBO_REF=cc0290d

SHELL ["/bin/bash", "-c"]

# Install locale
RUN apt-get update \
  && apt-get -y --quiet --no-install-recommends install \
    locales \
  && locale-gen en_US.UTF-8 \
  && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
  && rm -rf /var/lib/apt/lists/*
ENV LANG=en_US.UTF-8

# Install timezone
RUN ln -fs /usr/share/zoneinfo/UTC /etc/localtime \
  && apt-get update \
  && apt-get -y --quiet --no-install-recommends install \
    tzdata \
  && dpkg-reconfigure --frontend noninteractive tzdata \
  && rm -rf /var/lib/apt/lists/*

# Install base tools and graphics/Mesa libraries
RUN apt-get update \
  && apt-get -y --quiet --no-install-recommends install \
    bash-completion \
    build-essential \
    ca-certificates \
    cmake \
    curl \
    git \
    gnupg \
    iputils-ping \
    lsb-release \
    pkg-config \
    python3-pip \
    python3-venv \
    sudo \
    vim \
    wget \
    libglvnd0 \
    libgl1 \
    libglx0 \
    libegl1 \
    libgl1-mesa-dri \
    libqt5svg5 \
    mesa-utils \
    libxext6 \
    libx11-6 \
  && rm -rf /var/lib/apt/lists/*

# Install Gazebo Harmonic, Python gz bindings, and ardupilot_gazebo prerequisites
RUN wget -qO /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg https://packages.osrfoundation.org/gazebo.gpg \
  && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null \
  && apt-get update \
  && apt-get -y --quiet --no-install-recommends install \
    gz-harmonic \
    libgz-sim8-dev \
    cppzmq-dev \
    python3-gz-transport13 \
    python3-gz-msgs10 \
    python3-gz-math7 \
    rapidjson-dev \
    libopencv-dev \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-libav \
    gstreamer1.0-gl \
  && rm -rf /var/lib/apt/lists/*

# Create a non-root user (remove default 'ubuntu' user at UID 1000 first)
# Ensure render GID exists to avoid 'groups: cannot find name for group ID ...'
RUN (userdel -r ubuntu 2>/dev/null || true) \
  && (groupmod -g $RENDER_GID render 2>/dev/null || groupadd -f -g $RENDER_GID render) \
  && (getent group $USER_GID >/dev/null || groupadd --gid $USER_GID $USERNAME) \
  && useradd -s /bin/bash --uid $USER_UID --gid $USER_GID -m $USERNAME \
  && echo "$USERNAME ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
  && chmod 0440 /etc/sudoers.d/$USERNAME \
  && echo -e "\n# Added by bluerov2_gz Dockerfile:" >> /home/$USERNAME/.bashrc \
  && echo "source /usr/share/bash-completion/completions/git" >> /home/$USERNAME/.bashrc

USER $USERNAME
ENV USER=$USERNAME
ENV GZ_VERSION=harmonic

# Build ardupilot_gazebo standalone (no ROS 2)
WORKDIR /home/$USERNAME
RUN git clone --branch ros2 https://github.com/ArduPilot/ardupilot_gazebo.git \
  && cd ardupilot_gazebo \
  && git checkout "$ARDUPILOT_GAZEBO_REF" \
  && mkdir build \
  && cd build \
  && cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  && make -j"$(nproc)"

# Create Python venv inheriting system gz.* packages
COPY --chown=$USER_UID:$USER_GID docker/requirements.txt /tmp/requirements.txt
RUN python3 -m venv /home/$USERNAME/venv --system-site-packages \
  && /home/$USERNAME/venv/bin/pip install --no-cache-dir -r /tmp/requirements.txt \
  && rm /tmp/requirements.txt

ENV VIRTUAL_ENV="/home/$USERNAME/venv"
ENV PATH="$VIRTUAL_ENV/bin:${PATH}"
ENV GZ_SIM_SYSTEM_PLUGIN_PATH="/home/$USERNAME/ardupilot_gazebo/build"
ENV GZ_SIM_RESOURCE_PATH="/workspace/bluerov2_gz/models:/workspace/bluerov2_gz/worlds:/home/$USERNAME/ardupilot_gazebo/models:/home/$USERNAME/ardupilot_gazebo/worlds"
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute
ENV QT_X11_NO_MITSHM=1

WORKDIR /workspace/bluerov2_gz
CMD ["/bin/bash"]
