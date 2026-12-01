#!/bin/bash
# Builds the image. The root/admin passwords come from passwd.txt
# (line 1 = root, line 2 = admin), as in rosnav2_cyclone.
set -e
cd "$(dirname "$0")"

IMAGE_NAME="go1_route_nav"
TAG="latest"

if [ ! -f passwd.txt ]; then
  echo "passwd.txt is missing: copy it from ../rosnav2_cyclone/passwd.txt or"
  echo "create it from passwd.txt.example (line 1 = root password, line 2 = admin password)."
  exit 1
fi

echo "Building $IMAGE_NAME:$TAG for $(docker info --format '{{.Architecture}}')"
DOCKER_BUILDKIT=1 docker build \
  --progress=plain \
  --tag "$IMAGE_NAME:$TAG" \
  --secret id=pusrs,src="$PWD/passwd.txt" \
  .
echo "Build complete: you can now use ./run.sh"
