# LeRobot's official GPU image already contains Python, CUDA and training deps.
# Project code, datasets, models and caches are mounted at runtime.
ARG BASE_IMAGE=huggingface/lerobot-gpu:latest
FROM ${BASE_IMAGE}

USER root
RUN uv pip install --python /lerobot/.venv/bin/python3 \
    "transformers==5.5.4" "sentencepiece==0.2.3"

USER 1000:1000
ENTRYPOINT []

CMD ["sleep", "infinity"]
