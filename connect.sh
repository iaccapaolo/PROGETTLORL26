#!/bin/bash
# Open another terminal in the running project container.

CONTAINER_NAME=rl_project_cont

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -z "$(docker ps -q -f name=^${CONTAINER_NAME}$)" ]; then
  echo "[ERROR] Container $CONTAINER_NAME is not running: start it with ./start.sh"
  exit 1
fi

"$REPO_DIR/docker_scripts/docker_connect.sh" "$CONTAINER_NAME"