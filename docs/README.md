# Web UI: setup

The web UI is started from the `tesseract_docker` repository, option B of its [README](https://github.com/akhil-gunda/tesseract_docker/blob/ros2/README.md). It needs the mock robot, the planning server, the trajectory conversion
service and `kinematics_service`.

Then read the [UI guide](UI_GUIDE.md).

## Move the mock robot

The page plans, previews and publishes; it does not execute. To move the mock robot, use steps A1 and
A4 of the `tesseract_docker` README. They run the plan of the Python client, not the one on the page.
