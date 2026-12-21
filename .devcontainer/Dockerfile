ARG ROS_DISTRO=humble
FROM ros:humble-ros-base
ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive

# - rmw-cyclonedds-cpp: the RMW the bridge forces (launch + node), and it pulls in
#   ros-*-cyclonedds, the C library the node and test_opaque_type link (CycloneDDS::ddsc)
# - ament-cmake-gtest: test_links / test_opaque_type
# - iproute2: `ip -br addr`, to pick the `interface` parameter
# - clang-format: the version CI's format job also pins (Ubuntu 22.04's clang-format 14)
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        clang-format \
        cmake \
        curl \
        gdb \
        git \
        iproute2 \
        python3-pip \
        python3-vcstool \
        python3-yaml \
        sudo \
        tmux \
        vim \
        ros-${ROS_DISTRO}-ament-cmake-gtest \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=${USER_UID}
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} --create-home --shell /bin/bash ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

# The repo is bind-mounted at /workspace/src/syncai_dds_bridge on top of a named volume at
# /workspace. Create the mount point here so the volume is seeded with ros-owned directories;
# otherwise Docker creates src/ as root and nothing (e.g. syncai_common) can be added next to it.
RUN mkdir -p /workspace/src/syncai_dds_bridge /workspace/build /workspace/install \
             /workspace/log \
    && chown -R ${USER_UID}:${USER_GID} /workspace /home/${USERNAME}

COPY setup_env.sh /opt/ros_setup.sh
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && printf '. /opt/ros_setup.sh\n' > /etc/profile.d/10-ros.sh \
    && printf '. /opt/ros_setup.sh\n' >> /home/${USERNAME}/.bashrc

USER ${USERNAME}
ENV HOME=/home/${USERNAME}

ARG INSTALL_CLAUDE_CODE=false
ENV CLAUDE_CONFIG_DIR=${HOME}/.claude
ENV PATH=${HOME}/.local/bin:${PATH}
RUN mkdir -p ${CLAUDE_CONFIG_DIR} \
    && if [ "${INSTALL_CLAUDE_CODE}" = "true" ]; then \
        curl -fsSL https://claude.ai/install.sh | bash; \
    fi

WORKDIR /workspace
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/bin/bash"]
