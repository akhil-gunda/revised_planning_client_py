"""The pages of the guide panel. Background: tesseract-guide.md.

The failure texts are those of Tesseract 0.35 (the planners and the Task Composer steps), of the
revised planning server and of this UI. Keep them as the program writes them: users search for
them.

A page is ``(title, text)``, or ``(title, ((title, text), ...))`` for a page of sub-pages.
"""

INTRO = """**Plan a motion for the robot, check it, tune it.**

Two things can move the robot: **Execute**, after a confirmation and only when the trajectory
executor was started with execution enabled; and **Publish Plan**, if what listens on the topic
moves a robot. Planning, playback and previews move nothing.

Planning failed? Paste the message into **Search** above, or open **When planning fails** below."""

FIRST_PLAN = """1. **Check the Status line** in the box at the bottom right: it should say *connected*.
   Click a name on a side strip to open that panel.
2. **Add a waypoint** (*Program* panel, under *Waypoints*), or open a saved program under
   *Open a program*.
   - **+ Cartesian waypoint:** a tool pose. It starts where the tool is now. Drag the arrows or rings
     in the 3D view, or type a pose under *Selected waypoint* and press **Apply pose**.
   - **+ Joint waypoint:** joint angles, from the arm now or from a named pose. Change them with
     the sliders under *Selected waypoint* and press **Apply joints**.
3. **Check the green see-through robot.** For a Cartesian waypoint it is a *guess*:
   *Inverse kinematic solutions for waypoint* lists the ways to reach the pose. **Pin** one to
   require it.
4. **Pick a pipeline** under *Robot and planner*. Start with `TrajOptPipeline` if the way is clear,
   `FreespacePipeline` if something is in the way.
5. In the box at the bottom right, press **Plan**. The plan starts from where the arm is now.
6. Press **▶ Play** in the same box and watch the blue see-through robot.
7. Look at the plan in **Results** and **Plan Result Analysis**.
8. **Save** the program under *Waypoints* to run it later with the command-line client."""

PAGE = """| Where | What it holds |
|---|---|
| **Guide** (left) | These pages, and a search over them |
| **Program** | Group, IK solver, pipeline, program profile; opening and saving programs; the waypoints; the selected waypoint and its IK solutions |
| **Profile** | The planner settings of the chosen pipeline, task by task |
| **Results** | The shown plan, the list of plans, reached poses, comparison, settings sent |
| **Plan Result Analysis** | Plan check, joint plots, task graph of the shown plan |
| **Scene** | Obstacles added to the planning server |
| **Box, bottom right** | Plan, Cancel planning, Play, the trajectory slider, playback options, Status, Reset view |
| **Execute** bar (top right) | Runs the shown plan on the robot. Opens by itself while a motion runs |
| **Publish Plan** bar (top right) | Publishes the shown plan on a ROS topic |

The strips and bars start closed. When a panel is closed and reopened, its sections go back to how
they start. Panels can be dragged wider at their edge."""

SCENE_3D = """| In the 3D view | Meaning |
|---|---|
| Solid robot | The arm now |
| Green ghost | The selected waypoint, before planning |
| Red ghost | That pose collides |
| Blue ghost | The planned motion. Over a green one it looks blue-green: they agree |
| Yellow ball | Selected waypoint |
| Blue / grey ball | Cartesian / joint waypoint (click to select) |
| Blue line | Tool positions along the shown plan, joined by straight lines |
| Orange line | The same for the plan you compare it with (*Compare with previous plans*) |

Drag with the mouse to turn the view, right-drag to move it, scroll to zoom. **Reset view** brings
back the starting viewpoint."""

BASICS = """A plan request has four parts.

- **Environment:** the robot, its collision shapes and the obstacles. It lives in the planning
  server. This page does not send it; the server uses its own copy.
- **Program:** *what* to do. A start, then your waypoints in order.
- **Profiles:** *how* to plan. Named settings.
- **Pipeline:** *which steps* run, for example OMPL, then TrajOpt, then a contact check, then timing.

A pipeline returns a checked and timed trajectory, or nothing. If one step fails, the whole plan
fails. (`…NPC…` pipelines have no contact check.)

**The program**

- **Start:** added by the page from where the arm is when you press Plan. The planner does not
  check that the arm is still there later.
- **Cartesian waypoint:** a tool pose in the working frame. It needs inverse kinematics (IK).
- **Joint waypoint:** joint angles. Every pipeline must reach exactly these.
- **Move type `FREESPACE`:** any collision-free way. **`LINEAR`:** the tool should go in a straight
  line. Not every pipeline keeps it: read the pipeline's card.
- **Move profile:** the name on each waypoint. **Program profile:** one name for the whole program."""

WAYPOINTS = """**Inverse kinematics (IK)** finds joint angles that put the tool at a pose. A 6-joint arm
usually has several answers (shoulder, elbow and wrist each one way or the other). Some joints can
also turn more than one revolution, which gives copies at ± 360°.

**Inverse kinematic solutions for waypoint** (*Program* panel, below the selected waypoint) lists
them:

- **State:** *free*, or why it cannot be used (joint limit, collision).
- **Closest links:** the nearest pair within 5 cm. A negative distance means they overlap.
- **Usable copies:** how many ± 360° copies are free.
- **▶** marks the one the green ghost shows.

The order is a guess. How each pipeline chooses:

| Planner | What it does with a Cartesian waypoint |
|---|---|
| TrajOpt | No IK list: it optimises from the start pose to a nearby local solution |
| OMPL | Every collision-free solution is a goal; the random search takes the first it reaches |
| Descartes | Samples the pose, solves IK, picks the cheapest chain through all waypoints |

**Pin this solution** turns the waypoint into joint angles. Use it when the planner picks the wrong
configuration or when TrajOpt fails from a poor start. **Unpin** goes back to the tool pose.

Warnings under *Selected waypoint*:

- **No IK solution:** the pose is out of reach, or the orientation cannot be held there. Move it
  closer, turn it, or check the working frame and IK solver.
- **Every IK solution collides:** the tool pose puts the arm or tool into something. Move or turn
  the waypoint."""

PROFILES = """A **profile** is a named set of planner settings. Each waypoint (move) and the program have a
profile name, and every task of the pipeline looks up those two names.

- **Move profile** (blue band): found by the **waypoint's** profile name. One waypoint.
- **Composite profile** (orange band): found by the **program's** name. The whole path: collision
  avoidance and smoothing in TrajOpt, speed in the timing step.
- **Solver and other program profiles** (grey band): also found by the program's name.
- A name with no entry gets Tesseract's built-in defaults, **not** your `DEFAULT` entry. No error.
- OMPL keeps its collision settings in its **move** profile, TrajOpt in its **composite** profile.

The **Profile** panel follows the pipeline: one folder per task, in the order the tasks run, with
the move profile first and then the program profiles. **(14 set)** in a folder's title: the chosen
names set 14 options there; the rest are Tesseract defaults.

1. Choose a waypoint, its **move profile** and the **program profile**.
2. Change a value in a task's folder. It applies at once. If the server refuses it, nothing changes.
3. `DEFAULT` and named profiles stay as they are: your change goes to a new name (`CUSTOM_1`, …).
   A move profile change is for the chosen waypoint only.
4. To keep the settings, type a name and press **Save move profile** (every waypoint gets it) or
   **Save program profile**.
5. **Plan** again and compare the plans.

Every option is shown. `●` marks one written in the profile; the others show what the server uses.
To unset one, choose **default:** in its list, or empty its box. A greyed option has no effect now;
hover over it to see why.

**pair_margins** is a table of link pairs. To add or change a pair, choose **first_link** and
**second_link** (its margins appear), type the margins and press **Set pair margin**. **Remove
pair** takes it out. `every moving link` as second_link does this for one obstacle and all of the arm.

Edits are lost when the page restarts unless you **Save profiles file**; then **save the program** too,
which holds the profile names."""

COLLISION = """Planners and the final check use the same two groups of settings. Distances are in metres,
joint steps in radians.

**contact_manager_config: what counts as a collision**

- **default_margin:** two parts closer than this collide. At `0` only overlap counts. A real cell
  needs some clearance, for example 0.01 to 0.02.
- **pair_margins:** another margin for chosen link pairs.
- **allowed_collisions:** pairs to ignore.

**collision_check_config: how the motion is checked**

| evaluator_type | Checks |
|---|---|
| `DISCRETE` | Only the poses the planner has. Can jump over a thin part (OMPL still checks in between) |
| `LVS_DISCRETE` | Also poses in between, no further apart than `longest_valid_segment_length` |
| `CONTINUOUS`, `LVS_CONTINUOUS` | The volume swept between poses. Safest, slowest |

**longest_valid_segment_length** is the length of the change of all joints together. Smaller is
stricter and slower.

**The usual trap:** the planner passes but `DiscreteContactCheckTask` fails, because the planner
checked less strictly. Give the planner a margin at least as large as the check's, and use
`LVS_DISCRETE`.

Tesseract defaults of the final check: `LVS_DISCRETE`, step 0.05, margin 0."""

PLANNERS = """Tesseract defaults. The profiles file may set other values.

**OMPL** (random search; finds a way around obstacles)

- One search per waypoint-to-waypoint part. **planning_time** (5 s) is for each part.
- **planners:** each entry runs in its own thread. Default: two `RRTConnect`.
- **optimize** (on): keeps searching for a shorter path until `max_solutions` (10) or the time is
  used up. **simplify** (off): shortens the found path.
- Results differ from run to run. The path is not smooth.

**TrajOpt** (optimiser; smooth, repeatable, local)

- It improves a first path. It **cannot change which side of an obstacle** the path passes.
- Each requirement is a **cost** (may be traded against others) or a **constraint** (must be met).
- **Move profile:** how the waypoint is held. Default: constraint, `coeff` 5 on each axis, no
  tolerance. A tolerance band, or `coeff` 0 on an axis, frees it.
- **Composite profile:** collision as cost and constraint (`collision_coeff_data`, margin buffer
  0.01), smoothing of velocity, acceleration and jerk.
- **Solver profile:** `max_iter` 50, `max_merit_coeff_increases` 5, `cnt_tolerance` 1e-4,
  `max_time` unlimited. A constraint is met when `coeff` × error is below `cnt_tolerance`.

**TrajOpt IFOPT:** the same idea with another solver and its own profiles and status names.

**Descartes** (chooses joint solutions for a tool path)

- **target_pose_fixed** (on): only the exact pose. Off: it also tries the pose turned about
  `target_pose_sample_axis` (tool z), in steps of `target_pose_sample_resolution` (90°).
- **enable_collision** (on) checks each solution. **enable_edge_collision** (off): the motion
  between them is **not** checked unless you turn it on.
- It does not search around obstacles and does not smooth."""

TIMING = """The planner finds the path. **IterativeSplineParameterizationTask** then adds times,
velocities and accelerations, using the robot's joint limits.

- **max_velocity_scaling_factor** and **max_acceleration_scaling_factor**: fraction of the limit,
  above 0, up to 1. This is the speed setting.
- It has a composite profile (whole program) and a move profile (one waypoint). **A move profile
  replaces both composite factors** at that waypoint. The server has a move entry `DEFAULT` with
  factor 1, so lowering only the composite factors does not slow waypoints named `DEFAULT`. The
  *Profile* panel warns about this.
- To slow the whole motion, set both.
- Positions do not change. Check the duration in *Results*: it does not scale exactly with the
  factor."""

REVIEW = """**Results**

- The top lines describe the shown plan and warn when the program, the scene or the arm changed
  since. **Plan** lists every plan of this session (✔ planned, ✘ failed, ■ cancelled); **‹ Older**
  and **Newer ›** step through them.
- **Reached poses:** the joints reached at each waypoint, the pose error, and whether it is the
  configuration previewed.
- **Compare with previous plans:** what was sent differently, and the other plan's tool path in
  orange. If nothing differs, a different result comes from the planner itself (OMPL is random).
- **Plan details and settings sent:** time per step, IK solver, profiles as sent.

**Playback options** (box at the bottom right): speed, loop, tool path.

**Plan Result Analysis** (plan check and joint plots need a successful plan)

- **Plan check:** Tesseract's trajectory check with your own margin and check type. It changes
  nothing. Pick a listed contact to see that pose and the closest points.
- **Joint plots:** joint values over the plan.
- **Task graph:** which steps ran, how long each took, which failed. It helps with a failed plan
  too, whenever it is shown."""

EXECUTE = """**Execute** (bar at the top right) runs the shown plan through the trajectory executor
(`ros2_control`), after a confirmation that names the hardware. The line under the button says why it
is disabled. Plans marked **can execute** in the *Results* list start where the robot is now.
**Cancel execution** cancels at the controller. **It is not an emergency stop.**

**Publish Plan** (bar beside it) publishes the shown plan once as
`trajectory_msgs/msg/JointTrajectory` on the topic you choose. The receiver decides what happens; a
robot may move at once. It cannot be undone from this page.

- It needs a subscriber on the topic, with the same message type and a compatible QoS.
- QoS: reliable, volatile, depth 1. A subscriber that starts later gets nothing.
- The time stamp is zero and `header.frame_id` is the working frame.
- *Delivery not confirmed:* it was published, but not every subscriber answered in time. Check the
  receiver **before** you publish again."""

OBSTACLES = """The **Scene** panel adds boxes, spheres and cylinders to the planning server's environment.
Tick **Edit scene** first.

- A change goes into the **live scene, for every client**.
- Plans made before the change can no longer be executed or published: plan again.
- Add objects before planning so that planners avoid them.
- **Scene files** saves and adds objects as `scenes/*.yaml` of this project."""

_READ = """A failed plan shows a message in *Status*, *Results* and a notification. It looks like
this:

`TrajOptMotionPlannerTask: Failed to find valid solution: OPT_PENALTY_ITERATION_LIMIT; Task
Composer task 'TrajOptPipeline' failed in node 'ErrorTask' … [status_code=0, return_value=0]`

- **The first part is the cause:** the step that failed and its message. Search these pages for it.
- The rest says the pipeline ended in `ErrorTask`. Every failure ends there, and `status_code=0`
  only means failed.
- Several steps may be listed, separated by `;`.
- `Exception thrown: …` means a step stopped with an error; the text after it is the cause.

**Where to look next:** *Results* → *Plan details* (time per step, settings sent); *Plan Result
Analysis* → *Task graph*; the planning server's log (`docker logs revised_planning_server`), which
often has more detail than the page, such as the two links in collision.

**A good first test:** one waypoint, `FREESPACE`, no added obstacles. If that works, add things back
one at a time."""

_BEFORE = """Nothing was planned. The message is in *Status* or a notification.

##### nothing to plan: add a waypoint first
Add or open a waypoint.

##### no joint state yet: the plan starts from the arm's current pose
Nothing publishes joint states. Start the robot driver or the mock, and check `/joint_states` and
`ROS_DOMAIN_ID`.

##### already planning · A profile change is still being applied
Wait, then press Plan again.

##### not planned: the trajectory executor is moving the robot
Wait for the motion to end, or cancel it.

##### cannot plan: the program uses undefined profile(s) X; defined: …
A waypoint or the program names a profile the profiles file does not have. Pick another name, create
it in *Profile*, or check *Profiles file* under *Robot and planner*.

##### cannot plan: … (anything else)
The text names the problem in the program or the profiles file, often a wrong field name or type in
the YAML.

##### the planning action '…' is not available
The planning server is not running or not visible: check its container, `ROS_DOMAIN_ID` and the
middleware (`RMW_IMPLEMENTATION`).

##### the planning server rejected the goal · sending the goal failed · planning failed: … · the planning action ended with status N
The request did not complete. Read the server log; restart the server if it crashed."""

_SERVER = """The server refused the request before or after the pipeline.

##### Failed to apply request-specific profile overrides: …
A profile value was rejected. The text names the entry. Common: a value out of range, a coefficient
list of the wrong length, `pair_margins` with `pair_margin_override_type: NONE`. Fix that value in
*Profile* or in the file.

##### Requested task '…' is not supported!
The message lists the available ones. The server does not have this pipeline. Choose a listed one. If the list is empty, the server's
`task_composer_config` is empty or wrong.

##### Requested executor '…' is not supported!
The server's Task Composer configuration has no such executor. Check that configuration.

##### Failed to convert structured planning program
The program has something the server cannot read. Check that client and server versions match.

##### Failed to obtain a cached planning environment
The server has no environment. Check its log: the robot description may not have loaded.

##### Task Composer returned an empty trajectory
The pipeline reported success with no states. Check the server log.

##### Structured planning request canceled …
Your cancel. The server first finishes the run it is doing, then drops the result.

##### Task Composer task '…' failed in node '…'
A step failed. Find the step's own message in front of it, and its page here."""

_MINLENGTH = """`MinLengthTask` adds waypoints between yours before the planner runs. It does not check
collisions.

##### MinLengthTask, failed to subdivid! *(spelled so by Tesseract)*
It could not build the first path from the program. Check for a waypoint far out of reach, a wrong
working or tool frame, or an unknown group or IK solver.

Note: if IK finds no solution for a waypoint, the first path repeats the pose before it. The planner
after it then starts from a poor path, so a reach problem may appear as a planner failure."""

_OMPL = """From `OMPLMotionPlannerTask`.

##### All goal states are either in collision or outside limits *(exception)*
No IK solution of a goal is usable. Check *Inverse kinematic solutions for waypoint*. Move or turn
the waypoint, reduce the margin in OMPL's **move** profile, allow the pair if the contact is
expected, or check the obstacle's size and place.

##### All start states are either in collision or outside limits *(exception)*
The same for a Cartesian start.

##### Goal state is in collision · Start state is in collision *(server log only)*
A joint pose (waypoint or the arm now) collides. Planning then usually fails. The log names the two
links and the distance. Move the arm or waypoint, or fix the obstacle or margin.

##### Failed to find valid solution: Exceeded allowed time
No path within `planning_time`. Raise it; add planners (or another type); reduce the margin; check
that the goal can be reached at all (an enclosed goal never will); try a waypoint in between.

##### Failed to find valid solution: *(nothing after the colon)*
The same. With `optimize: false` OMPL gives no reason.

##### Failed invalid input: …
The request given to the planner was empty or had no environment. Check the server log.

##### OMPLRealVectorMoveProfile: Failed to parse yaml config!
A wrong value in the OMPL profile of the server's configuration.

OMPL is random: one failure in a narrow space may succeed on the next run. If it often does, give
it more time."""

_TRAJOPT = """From `TrajOptMotionPlannerTask`: **Failed to find valid solution: STATUS**.

##### OPT_PENALTY_ITERATION_LIMIT
Constraints are still not met after all penalty rounds. Most often the task **cannot be met** from
this start. Check in this order:

1. The waypoint is reachable: its IK list has a free solution.
2. The start and the goal are not in collision, with the **planner's** margin.
3. The first path does not go *through* an obstacle. TrajOpt cannot go to the other side: use
   `FreespacePipeline` or add a waypoint around it.
4. The start is not singular (arm straight up or fully stretched). Start from a bent pose.
5. **Pin** a solution so the goal is a joint target.
6. Give slack: a tolerance band (for example ± 1 mm), or free the turn about the tool z axis.
7. Lower `default_margin` of the collision constraint, or give single pairs their own margin.

Only then raise `max_merit_coeff_increases`.

##### OPT_SCO_ITERATION_LIMIT
`max_iter` reached with constraints not met. Raise `max_iter`; give a better first path (waypoint in
between, `FreespacePipeline`); loosen tolerances.

##### OPT_TIME_LIMIT
`max_time` passed. Raise it, or make the problem smaller (smaller `min_length`, `DISCRETE` instead
of `LVS_*`).

##### OPT_FAILED
The inner solver (OSQP) failed more than `max_qp_solver_failures` times. Look for very large or very
unequal coefficients and contradicting constraints; undo recent solver settings.

##### INVALID · OPT_STATUS_UNKNOWN
No valid solver result. Check the server log and report it with the settings sent.

**OPT_CONVERGED** is success: it is never a failure.

##### Failed invalid input: …
TrajOpt could not build the problem. Texts you may see:

- *Inverted tolerance band*: a lower tolerance is above its upper one.
- *Invalid coeffs size …* / *Invalid lower (upper) tolerance size …*: use 1 or 6 values for a
  Cartesian waypoint, 1 or one per joint for a joint one.
- *… requires at least two (three, five) states*: too few waypoints for the smoothing. Raise
  `min_length`, or turn off acceleration or jerk smoothing.
- *Failed to find kinematic group for manipulator …*: wrong group or IK solver name.
- *both tcp_frame and working_frame are both static*: one of the two must move with the arm."""

_IFOPT = """From `TrajOptIfoptMotionPlannerTask`: **Failed to find valid solution: STATUS**. Only
`SQP_CONVERGED` is success. Change the `trajopt_ifopt_*` profiles; TrajOpt's are not read.

| Status | Meaning | Try |
|---|---|---|
| `SQP_PENALTY_ITERATION_LIMIT` | Constraints not met after all penalty rounds | As `OPT_PENALTY_ITERATION_LIMIT` |
| `SQP_ITERATION_LIMIT` | Iteration limit | Raise `max_iterations`, better first path |
| `SQP_TIME_LIMIT` | Time limit | Raise it, smaller problem |
| `SQP_FAILED` | The QP solve failed | Check coefficients and solver settings |
| `SQP_STOPPED_BY_CALLBACK` | Stopped from inside the server | Server log |
| `SQP_RUNNING`, `SQP_STATUS_UNKNOWN` | No final result | Server log |"""

_DESCARTES = """From `DescartesMotionPlannerTask`.

##### Failed to build graph
A waypoint has no usable joint solution, or building failed. The server log says which:

- *Descartes vertex failure: No IK solutions were found*: the pose is out of reach. Move it, check
  frames and IK solver, or free the turn about the tool axis (`target_pose_fixed` off).
- *Descartes vertex failure: All IK solutions found were in collision or invalid*: every candidate
  was filtered. Move the waypoint, sample more poses, lower the vertex margin, or check the obstacle.

##### Failed to find valid solution
No connected chain through all waypoints, usually because edge checks removed every link
(`enable_edge_collision`). Sample more poses, turn on `use_redundant_joint_solutions`, or add a
waypoint.

##### The solution generated has states outside the limits
A joint in the result is outside its limit. Check the joint limits and the IK solver.

##### DescartesMotionPlanner: Invalid profile · manipulator info is empty
A configuration problem: check the profile name, the group and the frames.

Descartes does not go around obstacles. If the path between waypoints collides, the contact check
fails: use `CartesianPipeline` or `FreespacePipeline`."""

_CONTACT = """From `DiscreteContactCheckTask`, which checks the finished path.

##### Contact(s) found: Step 4.3: [link_a, link_b] @ -0.0123

- **Step 4.3:** about 30 % of the way from state 4 to state 5, counting states from 0.
- **[link_a, link_b]:** the two parts.
- **@ value:** their distance in metres. Negative: they overlap by that much. Positive: closer than
  the check's margin.
- Only the first contact of each step is listed.

What to do:

1. Is one part an obstacle you added? Check its size and place in *Scene*.
2. Contact **between waypoints**: the planner checked too coarsely. Use `LVS_DISCRETE` (or a
   continuous type) and a smaller `longest_valid_segment_length` in the planner.
3. Distance close to 0 or positive: give the planner a margin at least as large as the check's.
4. At the start or end of the path: that pose itself collides. Move it.
5. TrajOpt cannot find the other side: use `FreespacePipeline`.
6. With OMPL, plan again: another random path may be free.
7. A contact that is expected (tool touching a part): allow that pair, or set its margin.

Do not turn the check off or use an `NPC` pipeline just to get a plan.

##### Input data '…' is not correct type · Input to … must be a composite instruction
The pipeline itself is set up wrongly. Check the server's Task Composer configuration."""

_ISP = """From `IterativeSplineParameterizationTask`. The path was found; timing it failed.

##### Failed to perform iterative spline time parameterization for process input: …
Check the scaling factors (above 0, up to 1), the joint velocity and acceleration limits (positive;
`velocity_limits` only with `override_limits`) and that the path has enough different points. The
server log names the joint and value.

##### IterativeSplineParameterization, velocity scale factor must be greater than zero! *(exception)*
A scaling factor is 0 or negative. Tesseract writes *velocity* for the acceleration factor too.

##### Iterative spline time parameterization found no MoveInstructions to process
The step got an empty program.

##### tried to cast CartesianWaypointPoly to StateWaypointPoly
The program has no joint-space start. This page always adds one; a program file run elsewhere may
not."""

_NO_ERROR = """**The plan succeeds but the motion is wrong**

- **My profile change did nothing.** The name does not match (then Tesseract defaults apply), the
  pipeline does not run that task, or the option is greyed. Check *Plan details and settings sent*.
- **The tool leaves the line on a `LINEAR` move.** TrajOpt can change joint solution between two
  waypoints, and OMPL does not keep the line. Use `CartesianPipeline` and watch the playback.
- **The arm turns far round (a wrist turns 360°).** Another IK solution was chosen. Pin the one you
  want.
- **Every run differs.** OMPL is random.
- **It still moves fast after lowering the speed.** Set the move profile's factors too (see *Speed
  and timing*).
- **It passes very close to an obstacle.** The margin is 0. Set `default_margin` in the planner and
  in the check.
- **It collides in reality but not here.** The obstacle is missing or misplaced in the scene, or an
  `NPC` pipeline or too coarse a check was used."""

_TABLE = """| Message starts with | Page |
|---|---|
| `nothing to plan`, `cannot plan`, `no joint state` | Before planning |
| `Failed to apply …`, `Requested … not supported` | Refused by the server |
| `MinLengthTask` | MinLengthTask |
| `OMPL…`, `All goal states`, `Exceeded allowed time` | OMPL |
| `OPT_…`, `Failed invalid input` | TrajOpt |
| `SQP_…` | TrajOpt IFOPT |
| `Failed to build graph`, `Descartes` | Descartes |
| `Contact(s) found` | Contact check |
| `… time parameterization …` | Timing step |"""

_ACT = """**Execute is disabled:** the reason is written under the button.

| Reason | What to do |
|---|---|
| no plan with a motion is shown | Plan, or choose a successful plan |
| the trajectory executor is not running | `scripts/planning.sh executor` |
| execution is disabled … `allow_execution` | Restart the executor with execution enabled, only when the robot may move |
| the arm is not where this plan starts | Plan again from where the arm is |
| the scene or the planning server changed | Plan again |
| the scene of this plan is not known | Plan again, without changing the scene meanwhile |
| the executor's robot file is for another environment | Start the executor for this robot |
| no active trajectory controller / not supported / several | Check `ros2 control list_controllers` |
| no joint state … / … is … s old | Check the driver and `/joint_states` |
| the robot is moving | Wait until it stands still |
| '…', which the plan does not move, was at … | A gripper or other joint moved: plan again |
| `UR: …` | On the teach pendant: External Control running, robot RUNNING, safety NORMAL |

After execution, a result starting `refused:` means nothing was sent to the controller.
**unknown** means the result was lost: **check the robot itself** before doing anything.

**Publish Plan is disabled**

| Reason | What to do |
|---|---|
| no topic is chosen | Choose a topic |
| … is not a topic name / already has the type … | Choose another topic |
| … is used by this UI for another message | Choose another topic |
| no subscriber on … | Start the receiver; check name, type, QoS and domain |
| the arm or scene messages (as for Execute) | Plan again, or wait |"""

FAILURES = (
    ('How to read a failure', _READ),
    ('Find your message', _TABLE),
    ('Before planning', _BEFORE),
    ('Refused by the server', _SERVER),
    ('MinLengthTask', _MINLENGTH),
    ('OMPL', _OMPL),
    ('TrajOpt (OPT_ codes)', _TRAJOPT),
    ('TrajOpt IFOPT (SQP_ codes)', _IFOPT),
    ('Descartes', _DESCARTES),
    ('Contact check', _CONTACT),
    ('Timing step', _ISP),
    ('No error, wrong result', _NO_ERROR),
)

WORDS = """| Word | Meaning |
|---|---|
| Waypoint | One target of the motion |
| State | One pose of the planned path; the trajectory slider counts them from 0 |
| Move type | `FREESPACE` or `LINEAR` |
| IK (inverse kinematics) | Finding joint angles that put the tool at a pose |
| Configuration | One IK answer: for example elbow up or elbow down |
| Pin | Turn a Cartesian waypoint into the joint angles you chose |
| Seed (first path) | The rough path an optimiser starts from |
| Singularity | A pose where the arm loses a direction of motion |
| Margin | The clearance below which two parts count as colliding |
| Constraint / cost | Must be met / is traded against other costs |
| Planning scene | The server's model of the robot and obstacles |
| TCP / tool frame | The point and axes on the tool that waypoints refer to |
| Working frame | The frame waypoint poses are given in |
| Profile / pipeline | How to plan / which steps run |"""

# (title, text or sub-pages). The pipeline pages come after the first BEFORE_PIPELINES of these.
BEFORE_PIPELINES = 5
SECTIONS = (
    ('Your first plan', FIRST_PLAN),
    ('The page', PAGE),
    ('What you see in 3D', SCENE_3D),
    ('Basics: what a request holds', BASICS),
    ('Waypoints and IK', WAYPOINTS),
    ('Profiles in short', PROFILES),
    ('Collision settings', COLLISION),
    ('Planner settings', PLANNERS),
    ('Speed and timing', TIMING),
    ('Results and analysis', REVIEW),
    ('When planning fails', FAILURES),
    ('Execute and Publish Plan', EXECUTE),
    ('Execute or Publish Plan refused', _ACT),
    ('Obstacles (Scene)', OBSTACLES),
    ('Words used here', WORDS),
)
