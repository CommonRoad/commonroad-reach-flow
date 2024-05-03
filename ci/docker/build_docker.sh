#! /bin/bash

REGISTRY=gitlab.lrz.de:5005
IMAGE_BASE=$REGISTRY/cps/commonroad/commonroad-reach-flow

function build_and_push_docker { # image tag
  docker build -t $1:$2 .
  docker push $1:$2
  docker tag $1:$2 $1:latest
  docker push $1:latest
}

# Update this when creating a new version of the image
TAG=1.0

echo "Login with your LRZ GitLab credentials"
docker login $REGISTRY

# image for CI builds
cd ci
build_and_push_docker $IMAGE_BASE/ci $TAG

# manylinux image for cibuildwheel
cd ../manylinux
build_and_push_docker $IMAGE_BASE/manylinux2014_x86_64 $TAG

# musllinux image for cibuildwheel
cd ../musllinux
build_and_push_docker $IMAGE_BASE/musllinux_1_1_x86_64 $TAG

# restore working directory
cd ..

docker logout $REGISTRY
