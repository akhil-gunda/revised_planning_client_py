# Web UI: setup

The web UI is started from the `tesseract_docker` repository, step 7 of its [README](https://github.com/akhil-gunda/tesseract_docker/blob/ros2/README.md)
("Plan in the browser"). It needs the mock robot, the planning server, the trajectory conversion
service and `kinematics_service`.

Then read the [UI guide](UI_GUIDE.md).

## Execute on the mock

Executing from the page is not available on this branch yet: the `trajectory_executor` here is the
simpler one, without the interface the **Execute** panel uses. Move the mock robot with the "Execute"
step of the `tesseract_docker` README instead.
