# Project 3: forward kinematics and choreography

The project uses Python 3's standard library and an offline browser viewer.
No ROS, pip installation, CDN, or kinematics library is needed.

To learn the implementation, start with [LEARNING_GUIDE.md](LEARNING_GUIDE.md).
It walks through the message flow, Python modules, FK math, servo/FSM, threading,
and browser rendering, with four offline experiments in `learning/lab.py`.

## Start the example

Open two terminals. In **both**, go to this directory:

```sh
cd /Users/ethanpeterson/Documents/ROB511/project3-student-kit/starter/python
```

In terminal 1:

```sh
make build
make demo
```

Leave it running. In terminal 2:

```sh
make viewer
```

Open **http://127.0.0.1:8080** in Chrome or another current browser.

1. Click **Choose URDF** and select `examples/demo_arm.urdf`.
2. Click **Choose JSON** and select `examples/wave.json`.
3. Click **Run editor**. The arm raises, waves left and right, closes its gripper,
   and returns home. The sequence loops.
4. Drag to orbit, scroll to zoom, and Shift-drag to pan. **Fit robot** recenters
   the view. **Link names** and **Link axes** help inspect the robot.
5. **Pause** stops automatic state transitions; **Resume** continues them.

Use Ctrl+C in each terminal to stop its program. After extracting the submission,
use the directory containing its Makefile instead of the path above.

For a fuller articulated arm with flex poses, load `examples/flex_arm.urdf` and
`examples/flex_poses.json`. It has ten links, nine moving joints, and six poses.
See [the flex-arm instructions](examples/FLEX_ARM.md).

## Make your own choreography

For the flex arm's jar-opening and biceps-flex performance, keep `flex_arm.urdf`
loaded and choose `examples/open_jar.json`. See [the jar-opening walkthrough](examples/OPEN_JAR.md).

Read [CHOREOGRAPHY.md](CHOREOGRAPHY.md) for the JSON format and worked example.
The easiest way to create poses is in the viewer:

1. Load your URDF. It must be flat, already expanded XML, not a `.xacro` file.
2. Pause the FSM. To start a fresh table, replace the editor contents with
   `{"initial_state":"start","states":[]}`.
3. Use sliders or number boxes to pose joints. Wait for the robot to arrive.
4. Enter a unique pose name, such as `start`, and click **Add pose to editor**.
   This captures the actual joint positions.
5. Pose the robot again and capture another state, such as `wave`.
6. Edit each state's `transitions` and `on_arrival` to connect the states. Use
   `hold_seconds` to linger at a pose. The choreography guide shows exactly how.
7. Click **Run editor** to validate and start the table. Invalid deployment leaves
   the previous choreography in effect and displays an error.
8. Click **Download JSON** to save a portable copy to your computer.

**Save draft** stores the editor in `fsm/<name>.json` beside the Makefile.
Names use letters, digits, underscores, or hyphens. **Refresh** lists saved files;
**Load draft** brings one into the editor. Saving/loading a draft does not run it:
click **Run editor** to deploy. Saved files survive restarts.

**Read running table** copies the active table into the editor. The dropdown and
**Take transition** take a named transition while running. The dropdown reflects
 the last table deployed or read in this viewer.

Pause stops FSM transitions, not the servo: joints finish moving to their current
 targets. Sliders replace those targets. **Reset to middle** pauses the FSM and
sets bounded joints to their limit midpoint, continuous joints to zero.
**World pose** moves the whole robot; X/Y/Z use metres and yaw uses radians.

## Record your portfolio video

Create a choreography of your own and choose a good camera angle. **Presentation**
hides the editing panel; Escape brings it back. In Chrome/Edge, click **Record
video**, let the robot perform, then click **Stop recording**. This downloads
`robot-choreography.webm` containing the canvas at 30 fps, without audio or controls.
If your browser cannot record WebM, use your computer's screen recorder. Convert
 to MP4 separately if your portfolio platform requires that format.

The handout requires a video **and** a page on your course portfolio website.
[examples/portfolio_page.html](examples/portfolio_page.html) is a starting point:
replace the text, put your recording beside it, and incorporate it into your
portfolio. Describe the robot, your choreography, and how the viewer draws it from
`/xform_world`. Recording your own performance and publishing remain your work.

The kit's Fetch URDF is `../../robots/fetch/fetch.urdf`. Load it with **Choose URDF**
and use `examples/fetch_wave.json` for its matching example. Its mesh files are not
supplied, so this viewer shows its link skeleton, with names/axes, rather than mesh
surfaces. The bundled arm uses primitive visuals for complete offline geometry.
If you show Fetch, credit **Fetch robot description © Fetch Robotics, Inc.,
CC BY-NC-SA 4.0**. Keep `robots/fetch/LICENSE.md` with any redistributed Fetch URDF.

## How it works

Five cooperating node classes share one Python process:

| Node | Purpose |
| --- | --- |
| `param_server` | Store named parameters and per-name versions. |
| `robot_state_publisher` | Validate URDF, read joint positions, compute each parent-to-child transform, publish `/tf`. |
| `robot_world_state_publisher` | Traverse the latest `/tf` tree, apply the root's world pose, publish every link's matrix on `/xform_world`. |
| `joint_state_publisher` | Servo toward `/joint_trajectory` targets and publish `/joint_states`. Demo only. |
| `finite_state_machine` | Send a pose on state entry, watch arrival, wait any hold, and follow a named transition. Demo only. |

The Project 1 TCP/JSON gateway listens on `127.0.0.1:9095`. Messages are one JSON
object per newline over plain TCP. Services and local node callbacks use the same
bus. Each external connection has an output queue and writer, so a slow viewer
does not block other clients. Lines up to 4 MiB are supported.

The runtime uses unit quaternions. Each joint applies its URDF origin first and
motion second. Revolute/continuous axes are normalized; prismatic axes are used
as written. FK uses exact incoming positions without clamping; only the demo
servo clamps its own targets to limits. Each `/joint_states` replaces earlier
state; unnamed movable joints use zero. Both transform topics publish complete
messages at 10 Hz, even while idle. Invalid descriptions preserve the previous robot.

The viewer is an external client. `src/viewer.py` subscribes over TCP and serves
HTTP on port 8080. The browser applies each received column-major `/xform_world`
matrix and visual origin to primitive geometry on canvas. It does not recompute
robot FK. Both world and viewer are Z-up. URDF materials supply colors. Unavailable
meshes appear as a skeleton. Collision/inertial XML is retained as extension
metadata for later projects without validating its contents. Collision checking,
physics, xacro expansion, and mesh loading are outside this project.

## Graded runtime and command line

```sh
make run
```

This starts only the three graded nodes, with no robot loaded and no producers of
joint states, trajectories, or global poses. Use **make demo** for choreography.
The viewer can inspect `make run`, but its FSM and joint controls require demo mode.

With `make demo` running, a third terminal can use the CLI:

```sh
python3 src/control.py robot examples/demo_arm.urdf
python3 src/control.py choreography examples/wave.json
python3 src/control.py pause
python3 src/control.py pose shoulder=0.8 elbow=-0.4
python3 src/control.py resume
python3 src/control.py save my_dance examples/wave.json
python3 src/control.py list
python3 src/control.py load my_dance
```

`control.py load` loads **and deploys** the saved table. Other commands include
`joints` (names/limits), `reset`, and `fire <transition>`. Run
`python3 src/control.py --help` for the list. With `make run`, the same `robot`
command loads URDF; publish your own `/joint_states` over TCP to move it.

If a port is in use, stop its existing listener. Alternate ports are available
for local experiments:

```sh
python3 src/main.py --demo --port 9195
python3 src/viewer.py --runtime-port 9195 --port 8180
python3 src/control.py --port 9195 robot examples/demo_arm.urdf
```

Open http://127.0.0.1:8180 for this example. The grader uses 9095.
If the viewer says it is waiting, check the runtime terminal. If choreography
stalls, check exact joint names and limits: unknown joints or unreachable targets
cannot satisfy arrival. Robot switching does not stop the FSM automatically;
pause, load the new robot, then deploy a matching table.

## Checks and submission

```sh
make build
make test
make clean
```

`make test` invokes `tests/run_tests.py`, the required test entry point.
Tests use unused local ports and temporary save directories. They cover URDF
validation, checkpoint behavior, rotation math, final motion, world poses,
rates/late subscribers, servo/FSM services, saved drafts, and the HTTP viewer.
An optional developer UI check is `python3 tests/browser_smoke.py`; it requires
already-installed Playwright/Chromium, which are not runtime/build dependencies.

From the **student kit root**:

```sh
./make_submission.sh python
```

This packages the project with the Makefile at the archive root. Saved `fsm/*.json`
files are included; keep only drafts you want to submit. Build is offline and
`make run` requires no extra files or arguments. `make clean` removes bytecode
caches and preserves saved choreographies.

## Use the RX200 with rosbridge

The bundled `examples/rx200.urdf` is an expanded RX200 description based on the
official Interbotix model. Its BSD-3-Clause notice is in
`examples/INTERBOTIX-LICENSE.txt`. Mesh files are not included, so the browser
viewer displays the RX200 link skeleton. The Trossen
`trossen_arm_description` repository contains `mobile_ai`, `stationary_ai`, and
`wxai` models, not an RX200 model.

Start `make run` in this directory, then run `make viewer` in a second terminal.
Load `examples/rx200.urdf`, select **RX200 rosbridge**, enter the robot's host
and rosbridge WebSocket port (normally `9090`), and click **Connect**. The
viewer subscribes to `/rx200/joint_states`; after feedback arrives, **Send arm
target** publishes an explicit five-joint command to
`/rx200/commands/joint_group`. Commands are range-checked and require feedback
no older than three seconds. The gripper is not commanded.

## Run a choreography on an RX200 over USB

For choreography with the physical arm, use the sibling `rx200_driver`; this
is separate from the rosbridge panel above. The p3 `make arm` target starts
the FSM without a simulated joint-state publisher, so the USB driver can
publish measured arm positions and close the loop.

For a no-motion check, start `make demo` and `make viewer`, deploy
`rx200_driver/fsm/rx200_wave.json` in the viewer, then run `make dry-run` from
the sibling driver folder. It reads the arm but does not write servo goals.
Stop those processes after checking the result.

For the real choreography, start `make arm` here and `make viewer` in another
terminal, then run `make arm` from `rx200_driver`. Only after the driver is
connected, choose `rx200_driver/fsm/rx200_wave.json` in the viewer and click
**Run editor**. The U2D2 must be USB-connected to the driver host, and the arm
also needs its 12 V supply. The driver supports Linux, macOS, and Windows WSL2
with USB passthrough. Its macOS serial path still needs a physical U2D2/RX200
check. See the sibling driver's README for setup and safety details.
