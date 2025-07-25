#! /bin/bash

REGISTRY=gitlab.lrz.de:5005
IMAGE_BASE=$REGISTRY/cps/commonroad/commonroad-reach-flow

# Update this when creating a new version of the image
TAG=1.1

function build_and_push_docker { # image tag
  FULL_IMAGE=${IMAGE_BASE}/$1
  docker build --build-arg BASE_IMAGE=$1 -t ${FULL_IMAGE}:${TAG} .
  docker push ${FULL_IMAGE}:${TAG}
  docker tag ${FULL_IMAGE}:${TAG} ${FULL_IMAGE}:latest
  docker push ${FULL_IMAGE}:latest
}

echo "Login with your LRZ GitLab credentials"
docker login $REGISTRY

# build and push the images
for BASE_IMAGE in ci-base ci-clang ci-gcc; do
  build_and_push_docker $BASE_IMAGE
done

docker logout $REGISTRY
