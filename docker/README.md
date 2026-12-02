# Docker

Runs the clients of the revised planning server: the one-shot Python client, the web and desktop
planning UIs, the trajectory executor and an idle shell.

## Image

`Dockerfile` builds one image, `revised_planning_client_py_ui:jazzy-0.35`: the upstream
`ghcr.io/tesseract-robotics/tesseract_ros2:jazzy-0.35` image plus the message packages in
`dependencies.repos`, the web UI's Python packages and this repository.

The dependencies are cloned over HTTPS from public repositories; no credentials are needed
during the build.

```sh
export CURRENT_UID="$(id -u):$(id -g)"
docker compose build planning_web
```

All services share the image, so building one of them builds it for all. The code is copied into
the image: rebuild after a change.

**Known limitation:** the code in the image is read-only, so saving programs, scenes and profiles
from the planning UIs does not work here. It works from `tesseract_docker` with a built workspace.

## Run

Start the planning server and the robot first (`revised_planning_server/docker` and the robot's
repository), on the same `ROS_DOMAIN_ID`. Nothing here starts them.

```sh
docker compose up -d planning_web                      # http://localhost:8080
docker compose run --rm revised_planning_client_py     # one planning request
ALLOW_EXECUTION=1 docker compose up -d trajectory_executor
docker compose down
```

The executor moves the robot only when started with `ALLOW_EXECUTION=1`.

`planning_web` mounts the robot descriptions image (`ROBOT_DESCRIPTIONS_IMAGE` in `.env`), so that
image has to exist on this host. Use the one the planning server uses.

`planning_ui` needs X11 (`DISPLAY`, `XAUTHORITY`).

## From tesseract_docker

`tesseract_docker/compose.yaml` includes this file together with `compose/client.workspace.yaml`,
which mounts the colcon workspace over the image. There, the client built in the workspace takes
precedence over the one in the image.
