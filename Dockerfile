# Multi-target Dockerfile for FEF-AI 4SD Robot (`sim` and `pi` hardware targets)
# Build locally for simulation: docker compose build robot-sim
# Build for Raspberry Pi 5:     docker build --target pi -t fef4sd-robot:pi .

FROM python:3.11-slim-bookworm AS sim

ENV PYTHONUNBUFFERED=1 \
    OMP_NUM_THREADS=3 \
    OPENBLAS_NUM_THREADS=3 \
    ROBOT_PORT=8080 \
    DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      libglib2.0-0 \
      libgl1 \
      libgomp1 \
      fonts-dejavu-core \
      espeak-ng \
      curl \
      ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app

RUN pip install --no-cache-dir \
      flask \
      "numpy<2.3" \
      "opencv-contrib-python-headless==4.12.0.88" \
      pillow \
      requests \
      pyserial \
      smbus2

COPY run.py config.json ./
COPY main ./main
COPY tools ./tools
COPY scripts ./scripts
COPY data/workbench_map.json ./data/workbench_map.json
COPY data/assets ./data/assets

RUN mkdir -p /app/output/models /app/data/logs \
    && find /app/scripts -name '*.sh' -exec chmod +x {} +

EXPOSE 8080

HEALTHCHECK --interval=15s --timeout=3s --start-period=10s --retries=3 \
  CMD curl -fsS "http://127.0.0.1:${ROBOT_PORT:-8080}/healthz" || exit 1

CMD ["python", "run.py"]


FROM sim AS pi

RUN apt-get update && apt-get install -y --no-install-recommends \
      i2c-tools \
    && pip install --no-cache-dir gpiozero lgpio \
    && rm -rf /var/lib/apt/lists/*

CMD ["python", "run.py"]
