FROM ubuntu:24.04

RUN apt-get update && apt-get install -y --no-install-recommends \
    gcc-arm-none-eabi \
    libnewlib-arm-none-eabi \
    make gcc libc6-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /project

CMD ["make", "build"]
