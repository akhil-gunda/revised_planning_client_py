# UI guide

A tour of the planning UI. For setup and start commands, see the [README](README.md).

All pictures show the UR5e cell on the mock robot.

![The page with the Guide and Program panels open](images/overview.png)

## The page

- **Left:** the built-in [guide](#guide-and-search).
- **Middle:** the 3D view. Drag to turn, right-drag to move, scroll to zoom.
- **Right:** the **Program**, **Profile**, **Results**, **Plan Result Analysis** and **Scene** panels,
  in the order you use them.
- **Bars at the top:** [**Execute**](#execute) and, below it, [**Publish Plan**](#publish-a-plan-to-a-topic).
- **Box at the bottom right:** **Plan**, playback with its options, the status line and **Reset view**.
  Reset view moves only the camera back to the starting view. It leaves the panels as they are.

When the page loads, **Program** is open and the other panels and bars are closed. Click the name on a
strip to open a panel, and `»` (or `«` for the guide) to close it. Several can be open at once, and you
can drag an edge to make them wider. A bar opens with `+` and closes with `−`. An open **Execute** bar
covers the **Publish Plan** bar.

All sections in **Profile** and **Results** start closed, as do **Playback options** and **Inverse
kinematic solutions for waypoint**. The other sections in **Program**, **Plan Result Analysis** and
**Scene** start open.

| In the 3D view | Meaning |
|---|---|
| Solid robot | The robot now |
| Green see-through robot | Preview of the selected waypoint (red if it collides) |
| Blue see-through robot | The planned motion |
| Blue line | Tool positions along the plan, joined by straight lines |
| Orange line | The same for the plan you compare with, if you show its tool path |
| Purple object | A scene object that was added |
| Orange see-through robot | The contact you picked in Plan check |

## Guide and search

The **Guide** panel explains the page, pipelines, waypoints and IK, profiles, collision and planner
settings, speed, results, execution and publishing, and the scene. **When planning fails** has a page
for each stage of planning: it explains the common failure messages, including the TrajOpt `OPT_` and
`SQP_` status codes, and suggests fixes.

<img src="images/guide-search.png" alt="A search for a TrajOpt status code in the guide" width="420">

Type in **Search** to look through the whole guide. The matching passages replace the sections until
you press **Clear search** or empty the box.

- You can paste a whole error message. If it holds a message the guide explains, that explanation comes
  first. Use the first result: later ones may belong to another planner.
- Otherwise a result has every word you typed, in its text or in the names of its sections. If none
  has them all, the closest passages are shown.
- It ignores upper and lower case. It does not correct spelling or know synonyms.
- At most 15 results are shown. Add a word to narrow the search.

## Program

![A program with three waypoints, the first one selected](images/program.png)

- Pick the group, IK solver and pipeline under **Robot and planner**.
- Open a saved program, or add **+ Cartesian waypoint** or **+ Joint waypoint**.
- Select a waypoint to edit it under **Selected waypoint**. Drag its handle in the 3D view, or type a
  pose and press **Apply pose**. Warnings, for example that every IK solution collides, appear here.
- **Save the program** writes a Python file to `programs/`. It only overwrites files the page wrote.

For a Cartesian waypoint, **Inverse kinematic solutions for waypoint** lists the ways the arm can reach
the pose.

<img src="images/ik-solutions.png" alt="The inverse kinematic solutions of a waypoint" width="440">

This is a preview. The planner may choose another one. **Pin this solution** if you need that one.

## Profile

<img src="images/profiles.png" alt="The Profile panel with a move and a composite profile" width="300">

Profiles are the planner settings. The panel has one folder for each pipeline step, in the order they
run. Names are the same as in Tesseract and the profiles YAML. The header above each profile's settings
says what it applies to:

| Header | Applies to |
|---|---|
| Blue, **MOVE PROFILE** | The selected waypoint's profile name |
| Orange, **COMPOSITE PROFILE** | The whole program |
| Grey, **SOLVER PROFILE** or **PROGRAM PROFILE** | The whole program |

- Every option is shown. `●` marks the ones set in the profile.
- `DEFAULT` and saved profiles are never changed. Your edit goes to a new `CUSTOM_<n>` profile.
- **Save move profile** and **Save program profile** give it a name.
- **Save profiles file**, under **Profiles file**, writes it to disk.

Hover over a name or option to see what it does.

## Plan and results

![Playing back a plan](images/plan-and-play.gif)

Press **Plan** in the box at the bottom right, then **▶ Play**, which appears once there is a motion to
play. **Playback options**, in the same box, set the play speed, looping and the tool path. Planning
starts from where the robot is now and moves nothing.

<img src="images/results.png" alt="The Results panel with the reached poses" width="300">

Every plan stays in the **Plan** list of the **Results** panel until the page restarts. With more than
one plan, **‹ Older** and **Newer ›** step through them.

- **Reached poses:** the joints reached at each waypoint, the error, and how they compare with the
  preview.
- **Compare with previous plans:** what changed between two plans, including settings and the scene.
- **Plan details and settings sent:** the time per step and the profiles that were sent.

## Execute

Allow execution first (mock only, see the [README](README.md#execute-on-the-mock)). Then open the
**Execute** bar at the top.

<img src="images/execute-confirm.png" alt="The confirmation before a motion" width="340">

**Execute** runs the plan you are looking at, after you confirm. Older plans work too, as long as:

- the robot is where the plan starts,
- the scene hasn't changed since planning, and
- the gripper hasn't moved.

Plans that can run are marked **can execute** in the **Plan** list of **Results**. If the button is
greyed out, the line under it says why.

![The mock robot running a plan](images/execute.gif)

**Cancel execution** stops the motion at the controller. It is not an emergency stop. When a motion
starts, the **Execute** bar opens by itself so that this button is in sight. You can still close the
bar while the motion runs.

## Publish a plan to a topic

**Publish Plan** publishes the plan you are looking at, once, as a
`trajectory_msgs/msg/JointTrajectory` on a topic you choose, after you confirm. It does not need the
trajectory executor, and it does not depend on whether execution is allowed.

<img src="images/publish-plan.png" alt="The Publish Plan bar with a topic that has a subscriber" width="300">

1. Open the **Publish Plan** bar and then **Topic**. To search, press **Ctrl+A** in the box and type.
   The list has every ROS 2 topic the page can see, `trajectory_msgs/msg/JointTrajectory` topics first.
   A topic of another type can be chosen, but the button stays disabled. Start the receiver to get its
   topic listed: a new name cannot be typed in. To choose a topic at start, use the launch argument
   `send_trajectory_topic` or, with Docker Compose, `SEND_TRAJECTORY_TOPIC`.
2. Wait for the line below the button to report a subscriber.
3. Press **Publish Plan #…**, check the dialog and press **Publish**.

| In the message | Value |
|---|---|
| `joint_names`, `positions`, `velocities`, `accelerations`, `time_from_start` | as planned |
| `effort` | empty |
| `header.stamp` | zero: a `joint_trajectory_controller` starts it at once |
| `header.frame_id` | the plan's working frame |

QoS: reliable, keep last 1, volatile. A receiver that starts later gets nothing. A receiver that
requires transient-local does not connect.

The button is disabled without a successful plan or a subscriber, when the topic has another message
type, while planning, executing or changing the scene, and when the planning scene or server
changed since the plan. The dialog **warns, but lets you publish**, if the program changed since the
plan, or if the arm or another joint is not where it was planned, or is not known.

**The receiver must check the trajectory and where the robot is before it moves anything.** A
controller's `~/joint_trajectory` topic can move the robot as soon as you press **Publish**.
"Delivered" only means that the message arrived, not that it was accepted or run.

## Plan check

![A contact between the gripper and a box, shown in 3D](images/plan-check.png)

In **Plan Result Analysis**. This runs Tesseract's trajectory collision check on the shown plan, in the scene as it is now.

- Choose the check `type`, margin, segment length and `exit_condition`. They start from the plan's
  own contact check settings, and your changes aren't saved.
- Pick a **Contact** to see the robot there, with the two closest points.
- With a margin above zero, links that are always close show up at every step.

Here the box was added after planning, so the page says the scene has changed. A passing check does
not make an old plan executable again.

## Joint plots

<img src="images/joint-plots.png" alt="Position, velocity and acceleration of one joint" width="300">

In **Plan Result Analysis**. The planned position, velocity and acceleration of one joint. The dashed lines are the limits loaded
in Tesseract. These are planned values, not measurements.

## Task graph

<img src="images/task-graph-table.png" alt="The steps that ran, with times" width="300">

In **Plan Result Analysis**: the steps that ran, with their time and message. **Open task graph** shows the whole pipeline:

![The task graph of a TrajOptPipeline plan](images/task-graph.png)

Green steps succeeded, red ones failed and white ones didn't run. A bold arrow is the path taken. It
also works for failed plans. A failed plan has no motion to show.

## Scene

![A selected box with its 3D handle](images/scene.png)

Tick **Edit scene**, then add a box, sphere or cylinder. To move one, select it and drag its handle,
or type a pose. Removing asks you first.

- **Changes are live, for everyone** using the planning server. There is no undo.
- Only objects added after the server loaded the robot can be edited, whoever added them.
- Older plans can't be executed after a change.
- **Scene files** saves or loads one object per file in `scenes/`. This file format belongs to this
  project, not to Tesseract.
