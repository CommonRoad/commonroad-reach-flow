ARG BASE_IMAGE=ci-base
ARG BASE_TAG=latest
FROM gitlab.lrz.de:5005/tum-cps/commonroad-docker/${BASE_IMAGE}:${BASE_TAG}

# Install spot
ARG SPOT_VERSION="2.14.1.0-1"
RUN mkdir -p /etc/apt/keyrings && \
    wget -q -O - https://www.lrde.epita.fr/repo/debian.gpg | tee /etc/apt/keyrings/lrde-spot.gpg && \
    echo 'deb [signed-by=/etc/apt/keyrings/lrde-spot.gpg] http://www.lrde.epita.fr/repo/debian/ stable/' | tee -a /etc/apt/sources.list && \
    apt-get update && \
    apt-get install -y  \
        libspot-dev=$SPOT_VERSION  \
        libbddx-dev=$SPOT_VERSION  \
        libspot0=$SPOT_VERSION  \
        libspotltsmin0=$SPOT_VERSION  \
        libbddx0=$SPOT_VERSION && \
    rm -rf /var/lib/apt/lists/*
