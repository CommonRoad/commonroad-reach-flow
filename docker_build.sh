#!/usr/bin/env bash
set -euo pipefail

# ── Resolve git metadata ──────────────────────────────────────────────────────
GIT_COMMIT_HASH=$(git rev-parse HEAD)
GIT_COMMIT_DATE=$(git log -1 --format="%cd" --date=iso-strict)
GIT_COMMIT_MESSAGE=$(git log -1 --pretty=%B | tr '\n' ' ' | sed 's/"/'\''/g')
GIT_BRANCH=$(git rev-parse --abbrev-ref HEAD)
IMAGE_TAG="${GIT_BRANCH}-${GIT_COMMIT_HASH:0:7}"

echo "Building image commonroad-reach-flow"
echo "  Branch : ${GIT_BRANCH}"
echo "  Commit : ${GIT_COMMIT_HASH}"
echo "  Date   : ${GIT_COMMIT_DATE}"
echo "  Message  : ${GIT_COMMIT_MESSAGE}"

# ── Build via compose so all services share the same cached image ─────────────
docker compose build \
  --build-arg IMAGE_TAG="${IMAGE_TAG}" \
  --build-arg GIT_COMMIT_HASH="${GIT_COMMIT_HASH}" \
  --build-arg GIT_COMMIT_DATE="${GIT_COMMIT_DATE}" \
  --build-arg GIT_BRANCH="${GIT_BRANCH}" \
  --build-arg GIT_COMMIT_MESSAGE="${GIT_COMMIT_MESSAGE}"

echo "Done."
