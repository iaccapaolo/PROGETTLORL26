#!/bin/bash
# Start the project container: builds the image if missing, then runs it
# with the src/ folder of this repository mounted as the ROS 2 workspace.

IMAGE_NAME=rl_project_img
CONTAINER_NAME=rl_project_cont

# Absolute path of the folder containing this script (the repository root)
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOCKER_DIR="$REPO_DIR/docker_scripts"

# The course script mounts /home/$USER/<folder>, so it needs src/ relative to the home folder
case "$REPO_DIR" in
  "$HOME"/*) SRC_FROM_HOME="$(realpath --relative-to="$HOME" "$REPO_DIR/src")" ;;
  *) echo "[ERROR] The repository must be inside $HOME (found in $REPO_DIR)"; exit 1 ;;
esac

# Only one container with this name can run at a time: if it is already running,
# open another terminal in it (like connect.sh) instead of starting a new one
if [ "$(docker ps -q -f name=^${CONTAINER_NAME}$)" ]; then
  echo "Container $CONTAINER_NAME is already running: opening another terminal in it"
  exec "$REPO_DIR/connect.sh"
fi

# Build the image only the first time (or after it has been deleted)
if ! docker image inspect "$IMAGE_NAME" > /dev/null 2>&1; then
  echo "Image $IMAGE_NAME not found, building it..."
  (cd "$DOCKER_DIR" && ./docker_build_image.sh "$IMAGE_NAME") || exit 1
fi

echo "Mounting $REPO_DIR/src as /home/user/ros2_ws/src"
"$DOCKER_DIR/docker_run_container.sh" "$IMAGE_NAME" "$CONTAINER_NAME" "$SRC_FROM_HOME" \
  bash -c "source /opt/ros/humble/setup.bash && cd ~/ros2_ws && colcon build --symlink-install; exec bash"