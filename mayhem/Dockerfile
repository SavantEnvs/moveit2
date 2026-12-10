# syntax=docker/dockerfile:1.7
#
# Commit-image Dockerfile, STANDALONE form. moveit2 cannot build on ghcr.io/savantenvs/base: that
# Debian trixie image has no ROS 2 (rclcpp, rosidl message packages, srdfdom, generate_parameter_library
# are not packaged for Debian, and ROS 2 Rolling publishes binaries only for Ubuntu 26.04). So this
# starts from the official ROS 2 Rolling image, pinned by digest, and replicates the base contract
# (SPEC §6.1): the mayhem/agent/sandbox identities, the CC/CXX/SANITIZER_FLAGS/LIB_FUZZING_ENGINE
# ENV, version-matched clang-19 + libFuzzer/ASan/UBSan runtimes, and the standalone fuzz driver.
#
#   DOCKER_BUILDKIT=1 docker build -f mayhem/Dockerfile --build-arg COMMIT=$(git rev-parse HEAD) -t tag .

# ROS 2 Rolling ros-base on Ubuntu 26.04 (resolute), 2026 rolling image.
FROM ros@sha256:302c8389cf66783fd1d00e66ee0a32b69d45a04efcfe25663c6b5f2845b3a7d4

ARG COMMIT
ARG REPO_URL
ARG SOURCE_DATE_EPOCH
ARG SANITIZER_FLAGS
ARG COVERAGE_FLAGS=
ARG MAYHEM_JOBS=

USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Toolchain + the ROS 2 Rolling moveit_core binary packages (same version as this tree, 2.15.3): they
# provide every library the build links against. clang-19 + libclang-rt-19-dev = libFuzzer/ASan/UBSan.
RUN apt-get update \
 && apt-get install -yq --no-install-recommends clang-19 libclang-rt-19-dev llvm-19 lld-19 git make \
      ros-rolling-moveit-core \
 && rm -rf /var/lib/apt/lists/* \
 && for t in clang clang++ llvm-symbolizer llvm-ar llvm-nm llvm-ranlib; do \
      ln -sf /usr/bin/$t-19 /usr/local/bin/$t; done \
 && printf '/opt/ros/rolling/lib\n/opt/ros/rolling/lib/x86_64-linux-gnu\n' > /etc/ld.so.conf.d/ros-rolling.conf \
 && ldconfig

# Identities (SPEC §4): the ros image ships an 'ubuntu' user at uid 1000, which is the agent's uid.
RUN userdel -r ubuntu 2>/dev/null || true; groupdel ubuntu 2>/dev/null || true; \
    groupadd -g 2000 mayhem && useradd -m -u 2000 -g 2000 -s /bin/bash mayhem \
 && groupadd -g 1000 agent && useradd -m -u 1000 -g 1000 -s /bin/bash agent \
 && groupadd -g 10000 sandbox && useradd -m -u 10000 -g 10000 -s /usr/sbin/nologin sandbox \
 && mkdir -p /mayhem /opt/mayhem /opt/toolchains \
 && chown 2000:2000 /mayhem

# LLVM's run-once driver for the -standalone reproducers: a verbatim copy of the file the org base
# ships at the same path (compiler-rt's StandaloneFuzzTargetMain.c), committed under mayhem/.
COPY --chown=0:0 mayhem/StandaloneFuzzTargetMain.c /opt/mayhem/StandaloneFuzzTargetMain.c

ENV CC=clang \
    CXX=clang++ \
    LIB_FUZZING_ENGINE=-fsanitize=fuzzer \
    STANDALONE_FUZZ_MAIN=/opt/mayhem/StandaloneFuzzTargetMain.c \
    SANITIZER_FLAGS="-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -g" \
    SRC=/mayhem \
    ROS_DISTRO=rolling

USER mayhem
WORKDIR /mayhem
COPY --chown=2000:2000 . /mayhem

RUN bash mayhem/build.sh
RUN if [ -f mayhem/test.sh ]; then bash mayhem/test.sh; else echo "no mayhem/test.sh"; fi

LABEL org.opencontainers.image.source="${REPO_URL}" \
      org.opencontainers.image.revision="${COMMIT}" \
      rlenv.tier="commit" \
      rlenv.source_date_epoch="${SOURCE_DATE_EPOCH}" \
      rlenv.user="mayhem"

USER mayhem
WORKDIR /mayhem
