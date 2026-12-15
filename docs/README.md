# Web UI: setup

The web UI is started from the `tesseract_docker` repository, option B of its [README](https://github.com/akhil-gunda/tesseract_docker/blob/ros2/README.md). It needs the mock robot, the planning server, the trajectory conversion
service and `kinematics_service`.

Then read the [UI guide](UI_GUIDE.md).

## Move the mock robot

Start the executor so that it may move the robot (`ALLOW_EXECUTION=1 docker compose up -d
trajectory_executor`), plan, and press **Execute** in the floating bar at the top right. The bar says what is
against it (no executor, the arm is not at the plan's start, the scene changed since the plan), and a press
shows what will run and asks for a confirmation. **Cancel execution** is not an emergency stop.
