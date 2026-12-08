# syntax=docker/dockerfile:1
ARG BASE_IMAGE=sim-dual-arm/lerobot:current
FROM ${BASE_IMAGE}

USER root
WORKDIR /app
LABEL org.opencontainers.image.description="ROS-free RL teacher learning environment"

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
    libegl1 libgl1 libopengl0 libglvnd0

COPY requirements.txt /opt/dependencies/rl-requirements.txt
RUN --mount=type=cache,target=/root/.cache/uv \
    uv pip install --python /lerobot/.venv/bin/python3 \
    --constraint /opt/dependencies/rl-requirements.txt \
    --requirement /opt/dependencies/rl-requirements.txt

USER 1000:1000
ENTRYPOINT []
CMD ["sleep", "infinity"]
