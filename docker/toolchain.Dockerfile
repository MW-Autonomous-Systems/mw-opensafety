# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
# Toolchain image mwos-tool for the openSAFETY safety-node stack mw-opensafety.
# Purpose: one pinned, offline-capable image with host gcc, the arm-none-eabi cross toolchain,
# qemu-user (big-endian run of the tests), static analysis, coverage and the Python tools.
# ruff is not packaged in trixie: format is kept by hand (ruff-format style), mypy checks types.
# Build: docker build -t mwos-tool:0.1 -f docker/toolchain.Dockerfile docker
# The build context holds only this folder. Package versions are written to
# /etc/mwos-tool-versions.txt.
FROM debian:trixie-slim@sha256:8aa5a7bf5a1955bddbe7d74fcdd0b91ab30e74362a8b73af672b0481b35b44a0

ENV DEBIAN_FRONTEND=noninteractive
# Reason: the Debian mirror sometimes serves a half-synced index; retry update and install.
RUN for i in 1 2 3 4 5 6; do \
      apt-get update && apt-get install -y --no-install-recommends --fix-missing \
        make gcc libc6-dev gcc-arm-none-eabi libnewlib-arm-none-eabi binutils-arm-none-eabi \
        qemu-user cppcheck gcovr python3 python3-pydantic python3-yaml mypy && break; \
      sleep 20; done \
 && dpkg-query -W -f='${Package} ${Version}\n' make gcc gcc-arm-none-eabi binutils-arm-none-eabi \
      qemu-user cppcheck gcovr python3 python3-pydantic python3-yaml mypy \
      > /etc/mwos-tool-versions.txt \
 && rm -rf /var/lib/apt/lists/* \
 && useradd --create-home --uid 1000 --shell /bin/bash mwos

USER mwos
WORKDIR /w
