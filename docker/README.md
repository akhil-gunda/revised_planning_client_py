# Docker

Runs the Python clients of the revised planning server in one image. The planning server, the
trajectory conversion service and the robot are not started here.

## Image

`Dockerfile` builds `revised_planning_client_py:jazzy-0.35` on `ros:jazzy-ros-base`, with the message
packages from `dependencies.repos` and this repository:

- `tesseract_planning_interfaces` (Session-C, `ros2`): use the branch the planning server is built from.
- `tesseract_msgs` from `tesseract_ros2` `0.35.0`, the version in the planning server's image. If the
  message definitions differ, the client and the server do not find each other.

The dependencies are cloned over HTTPS from public repositories; no credentials are needed during the
build.

```sh
export CURRENT_UID="$(id -u):$(id -g)"
docker compose build
```

The repository is mounted over the source the image was built from (symlink install). Changes to
`config/`, `profiles/`, `scenes/` and the code are used on the next run. A new file in `config/`,
`profiles/`, `scenes/` or `launch/`, or a change to `setup.py`, needs `docker compose build`.
The container runs the branch that is checked out.

## Run

Start the planning server and the trajectory conversion service first, on the same
`ROS_DOMAIN_ID` (`.env`). Use the same `RMW_IMPLEMENTATION` as the server and the robot; the
[workshop quick start](../README.md#workshop-quick-start) uses `rmw_cyclonedds_cpp`.

```sh
docker compose run --rm revised_planning_client_py          # plan once
docker compose run --rm revised_planning_client_py <command>  # any other client
```

For example:

```sh
docker compose run --rm revised_planning_client_py \
  ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:=collision_scene
docker compose run --rm revised_planning_client_py \
  ros2 run revised_planning_client_py trajectory_executor
```

## From tesseract_docker

`tesseract_docker/compose.yaml` includes this file, so the same commands work there, with
`--no-deps` as in its README.
