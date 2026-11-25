# ARM GCC toolchain image for the STM32F407 firmware build.
# Build once:  docker build -f tools/docker/arm-build.Dockerfile -t k230-f407-arm-build .
# Use:         docker run --rm -v "$PWD":/src:ro -v "$PWD/build/arm":/out k230-f407-arm-build
FROM ubuntu:24.04

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        gcc-arm-none-eabi \
        libnewlib-arm-none-eabi \
        cmake \
        ninja-build \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
