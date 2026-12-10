ARG BASE_IMAGE=ci-base
ARG BASE_TAG=latest
FROM $CI_REGISTRY/cps/commonroad/commonroad-docker/${BASE_IMAGE}:${BASE_TAG}

# Install spot
ARG SPOT_VERSION="2.14.1"
RUN mkdir -p /spot && \
    cd /spot && \
    wget https://www.lrde.epita.fr/dload/spot/spot-${SPOT_VERSION}.tar.gz && \
    tar -xvzf spot-${SPOT_VERSION}.tar.gz && \
    cd spot-${SPOT_VERSION} && \
    ./configure --disable-python && \
    make -j$(nproc) && \
    make install && \
    ldconfig && \
    cd / && \
    rm -rf /spot
