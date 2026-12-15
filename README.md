# revised_planning_client_py

Python clients for the revised Tesseract planning server.

| Node | Job |
| --- | --- |
| `revised_planning_client` | Sends one planning goal (`GetMotionPlan`) and publishes the planned trajectory. |
| `modify_scene_client` | Adds or removes one object (box, sphere or cylinder) in the server's live environment. |
| `planning_web` | Planning UI in a browser (Viser), see [docs/UI_GUIDE.md](docs/UI_GUIDE.md). |
| `trajectory_executor` | Runs the latest planned trajectory on the controller when called. |

The nodes are independent. The planning client never changes the scene, the modify scene client
never plans, and the executor only runs what was planned. A scene change goes into the server's **live** environment: it stays for every
later planning request until it is removed.

## Workshop quick start

Start the workshop from [`tesseract_docker`](https://github.com/akhil-gunda/tesseract_docker/tree/ros2). Do its setup and step A1 (option A),
then plan from the `tesseract_docker` folder:

```bash
docker compose run --rm revised_planning_client_py
```

The run ends with `Planning succeeded`. In RViz, open the **Trajectory** tab of TesseractWorkbench.
Keep RViz open while planning: it only receives trajectories sent while it runs. To run the plan on
the mock robot, see step A4 of the `tesseract_docker` README.

### Try other examples

Edit these four lines in [`config/revised_planning_client.yaml`](config/revised_planning_client.yaml) (in
`revised_planning_client_py`, next to `tesseract_docker`), save, and run the
command above again. No rebuild is needed.

| `program` | `task_name` | `profiles_file` | `trajectory_name` |
| --- | --- | --- | --- |
| [`three_waypoints`](revised_planning_client_py/programs/three_waypoints.py) (default) | `CartesianPipeline` | [`config/planner_profiles.yaml`](config/planner_profiles.yaml) | `three_waypoints` |
| [`constraint_ee_down`](revised_planning_client_py/programs/constraint_ee_down.py) | `TrajOptPipeline` | [`profiles/constraint_ee_down_profile.yaml`](profiles/constraint_ee_down_profile.yaml) | `ee_down` |
| [`constraint_ee_down`](revised_planning_client_py/programs/constraint_ee_down.py) | `DescartesFPipeline` | [`profiles/constraint_ee_down_profile.yaml`](profiles/constraint_ee_down_profile.yaml) | `ee_down_descartes` |
| [`whiteboard_write`](revised_planning_client_py/programs/whiteboard_write.py) | `CartesianPipeline` | [`config/planner_profiles.yaml`](config/planner_profiles.yaml) | `whiteboard` |

Not every combination finds a solution. A failed run names the failing step, for example
`OPT_PENALTY_ITERATION_LIMIT` (the optimizer did not converge) or `Contact(s) found` (collision).

## Web UI

`planning_web` plans in the browser. Start it from `tesseract_docker` (option B of its README), then
read the [UI guide](docs/UI_GUIDE.md).

## Details

The clients run in Docker, from [docker/](docker/README.md). Start the planning server and the
trajectory conversion service first, on the same `ROS_DOMAIN_ID`. Then, in `docker/`:

```bash
export CURRENT_UID="$(id -u):$(id -g)"
docker compose build
```

Each command below runs one client in a one-off container; `<command>` stands for the `ros2`
commands in the next sections.

```bash
docker compose run --rm revised_planning_client_py <command>
```

## 1. Planning client

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py
```

It waits for the server and a complete `/joint_states` message, then plans the program (section 2; empty `program` plans from the current joints to `target_position` / `target_orientation`)
with the pipeline in `task_name`. All parameters are in
[`config/revised_planning_client.yaml`](config/revised_planning_client.yaml) and are listed in [config/README.md](config/README.md). A run
that works ends with `Planning succeeded: N trajectory states`. The yaml is read at launch, so editing
it needs no rebuild.

## 2. Example programs

A program (a module in [`revised_planning_client_py/programs/`](revised_planning_client_py/programs/)) says what to plan: waypoints and the profile name that selects the planner settings.
Set `program` (and `profiles_file`, `trajectory_name`) in `config/revised_planning_client.yaml`, then launch:

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py
```

| Program | What it plans |
| --- | --- |
| [`three_waypoints`](revised_planning_client_py/programs/three_waypoints.py) | The tool passes three poses in order, close to the table. The shortest program: read it first. |
| [`constraint_ee_down`](revised_planning_client_py/programs/constraint_ee_down.py) | Six waypoints along a line with the tool pointing down; yaw is free. |
| [`collision`](revised_planning_client_py/programs/collision.py) | Round a box, with a collision-config variant chosen by `PROFILE`. |
| [`whiteboard_write`](revised_planning_client_py/programs/whiteboard_write.py) | Writes text on a flat board. |

The planner profiles of an example are in [`profiles/`](profiles/)`<name>_profile.yaml` ([`config/planner_profiles.yaml`](config/planner_profiles.yaml) if it
has none). Set `task_name` (the pipeline) in `config/revised_planning_client.yaml` before launching, and for
`collision` add its box first with `scene:=collision_scene` (see section 3).
Edits to the yaml files and the programs are used on the next run. Adding a new file to `profiles/` or
`scenes/` needs one rebuild (in `docker/`):

```bash
docker compose build
```

## 3. Modify scene client

Run it **before** the planning client when a plan needs an object in the scene (the `collision`
program needs the box). A program's scene is the file [`scenes/`](scenes/)`<name>.yaml`:

```bash
ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:=collision_scene
ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:=collision_scene modify_scene:=remove
```

Without `scene:` it reads [`config/modify_scene_client.yaml`](config/modify_scene_client.yaml). A new scene is a copy of
[`scenes/collision_scene.yaml`](scenes/collision_scene.yaml); adding a file needs one rebuild.

It reads the environment's name from `/<monitor_namespace>/get_tesseract_information`, sends the change
to `/<monitor_namespace>/modify_tesseract` and exits: code 0 once the environment accepted it, 1 if it
was rejected or a service did not answer. The parameters (object name, shape, size, position, parent, `modify_scene`) are in [`config/modify_scene_client.yaml`](config/modify_scene_client.yaml)
and in each scene file.

To remove the object, set `modify_scene: remove` (only the name is used) and run it once. Parameters can
also be overridden without editing the yaml:

```bash
ros2 run revised_planning_client_py modify_scene_client --ros-args \
  -p modify_scene:=remove -p collision_object_name:=obstacle
```

## 4. Trajectory executor

```bash
ALLOW_EXECUTION=1 docker compose up -d trajectory_executor   # from this folder's docker/ directory
```

Without `ALLOW_EXECUTION=1` the executor never moves the robot: it keeps the plan, reports its status and
refuses every motion. Started by hand: `ros2 launch revised_planning_client_py trajectory_executor.launch.py
allow_execution:=true`.

It keeps the latest trajectory published on `trajectory_topic` and moves nothing until it is asked, either by
the **Execute** bar of the planning web page (which shows what will run and asks for a confirmation) or by
the services:

```bash
ros2 service call /trajectory_executor/execute std_srvs/srv/Trigger
ros2 service call /trajectory_executor/cancel std_srvs/srv/Trigger   # aborts a running motion
```

Before it sends the trajectory to the controller's `FollowJointTrajectory` action it checks, and says why when
it refuses: execution is allowed; a trajectory was received and none is running; the waypoint times increase;
the trajectory joints are `joint_names`; the planning server reports `environment_name`; the controller that
moves these joints is active; the arm is within `start_tolerance` of the first waypoint and standing still;
and for a UR the robot is running with a normal safety mode. `~/status` (`diagnostic_msgs/DiagnosticStatus`)
tells whether a motion could start now. Cancelling is not an emergency stop.

Its parameters (`trajectory_topic`, `controller_action`, `joint_names`, `environment_name`, `allow_execution`,
`start_tolerance`, `goal_time_tolerance`, `clear_after_success`) have defaults, for the UR5e of
`simple_ur_cell`, in [`trajectory_executor.py`](revised_planning_client_py/trajectory_executor.py).
