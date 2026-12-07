#!/usr/bin/env bash
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# One-command helper: build the image if needed, then open a shell in the
# container with this repository mounted at /ws.
#
#   ./run.sh              build (if needed) and open a shell
#   ./run.sh --rebuild    force a rebuild of the image first
#   ./run.sh --gui        forward X11 so RViz and the Gazebo GUI work (Linux)
#   ./run.sh --slim       build without GTSAM, Gazebo and the CARLA client
#   ./run.sh --exec       open another shell in the already-running container

set -euo pipefail

IMAGE="industrial-robust-autonomy:latest"
CONTAINER="ira_dev"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REBUILD=0
GUI=0
SLIM=0
EXEC_ONLY=0

for arg in "$@"; do
  case "$arg" in
    --rebuild) REBUILD=1 ;;
    --gui)     GUI=1 ;;
    --slim)    SLIM=1 ;;
    --exec)    EXEC_ONLY=1 ;;
    -h|--help) sed -n '3,11p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 1 ;;
  esac
done

# A second terminal into the running container, for fault injection while a
# mission is up.
if [ "$EXEC_ONLY" = "1" ]; then
  if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "container '$CONTAINER' is not running; start it with ./run.sh first" >&2
    exit 1
  fi
  exec docker exec -it "$CONTAINER" bash
fi

BUILD_ARGS=()
if [ "$SLIM" = "1" ]; then
  BUILD_ARGS+=(--build-arg BUILD_GTSAM=false
               --build-arg INSTALL_GAZEBO=false
               --build-arg INSTALL_USD=false
               --build-arg INSTALL_CARLA_CLIENT=false)
  echo ">> slim build: no GTSAM, no Gazebo, no USD, no CARLA client"
fi

if [ "$REBUILD" = "1" ] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo ">> building $IMAGE (GTSAM is compiled from source; first build is slow)"
  docker build "${BUILD_ARGS[@]}" -t "$IMAGE" -f "$REPO_DIR/docker/Dockerfile" "$REPO_DIR"
fi

DOCKER_ARGS=(
  --rm -it
  --name "$CONTAINER"
  --network host
  --ipc host
  -v "$REPO_DIR":/ws
  -w /ws
  -e "CARLA_HOST=${CARLA_HOST:-localhost}"
  -e "CARLA_PORT=${CARLA_PORT:-2000}"
)

if [ "$GUI" = "1" ]; then
  xhost +local:docker >/dev/null 2>&1 || true
  DOCKER_ARGS+=(-e "DISPLAY=${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1
                -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
fi

echo ">> entering container (repo mounted at /ws)"
docker run "${DOCKER_ARGS[@]}" "$IMAGE" bash
