# SPDX-License-Identifier: MIT
# Copyright (c) 2026 MW Autonomous Systems (MW-AS)
# Interop image mwos-iop: the openSAFETY 1.4 reference stack (mirror of the original project)
# as a test peer. Network is needed only at build time, for the clone of the mirror at the
# pinned commit. The 1.4 source stays inside the image at /opt/os14; it is never stored in
# this repository.
# Build: docker build -t mwos-iop:0.1 -f docker/iop.Dockerfile docker
FROM debian:trixie-slim@sha256:8aa5a7bf5a1955bddbe7d74fcdd0b91ab30e74362a8b73af672b0481b35b44a0
ARG OS14_COMMIT=630495210c5aab1b39884b7b5c8feef62e95f245
LABEL org.mwas.role="os14-peer" org.mwas.os14.commit="${OS14_COMMIT}"
# Reason: the Debian mirror sometimes serves a half-synced index; retry update and install.
RUN for i in 1 2 3 4 5 6; do \
      apt-get update && apt-get install -y --no-install-recommends \
        gcc libc6-dev make python3 git ca-certificates && break; sleep 20; done \
 && git clone -q https://github.com/rknall/openSAFETY.git /opt/os14 \
 && git -C /opt/os14 checkout -q "${OS14_COMMIT}" \
 && test "$(git -C /opt/os14 rev-parse HEAD)" = "${OS14_COMMIT}" \
 && rm -rf /opt/os14/.git \
 && apt-get purge -y --auto-remove git ca-certificates \
 && rm -rf /var/lib/apt/lists/*
ENV OS14=/opt/os14
WORKDIR /w
