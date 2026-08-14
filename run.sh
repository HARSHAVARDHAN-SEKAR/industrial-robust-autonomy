#!/usr/bin/env bash
# Copyright 2026 Harshavardhan Sekar. Apache-2.0
#
# One-command helper: build the image if needed, then drop into a shell in the
# container with this repository mounted at /ws.
#
#   ./run.sh            build (if needed) and open a shell
#   ./run.sh --rebuild  force a rebuild of the image first
#   ./run.sh --gui      also forward X11 so RViz works (Linux)

set -euo pipefail

IMAGE="industrial-robust-autonomy:latest"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REBUILD=0
GUI=0

for arg in "$@"; do
  case "$arg" in
    --rebuild) REBUILD=1 ;;
    --gui) GUI=1 ;;
    -h|--help) sed -n '3,12p' "$0"; exit 0 ;;
    *) echo "unknown option: $arg" >&2; exit 1 ;;
  esac
done

if [ "$REBUILD" = "1" ] || ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo ">> building $IMAGE"
  docker build -t "$IMAGE" -f "$REPO_DIR/docker/Dockerfile" "$REPO_DIR"
fi

DOCKER_ARGS=(
  --rm -it
  --name ira_dev
  --network host
  --ipc host
  -v "$REPO_DIR":/ws
  -w /ws
)

if [ "$GUI" = "1" ]; then
  xhost +local:docker >/dev/null 2>&1 || true
  DOCKER_ARGS+=(-e "DISPLAY=${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1
                -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
fi

echo ">> entering container (repo mounted at /ws)"
docker run "${DOCKER_ARGS[@]}" "$IMAGE" bash
