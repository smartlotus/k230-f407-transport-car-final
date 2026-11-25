# Linux GCC host-test image: Python 3.11 + gcc for tools/run.py test.
# Build once:  docker build -f tools/docker/host-gcc.Dockerfile -t k230-f407-host-gcc .
# Use:         docker run --rm -v "$PWD":/src -w /src k230-f407-host-gcc python -B tools/run.py test --suite firmware
FROM python:3.11-slim-bookworm

RUN apt-get update \
    && apt-get install -y --no-install-recommends gcc libc6-dev git \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
