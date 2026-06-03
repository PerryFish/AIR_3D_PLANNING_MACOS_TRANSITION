# RViz/Gazebo Recheck And Simulation Plan

## Test Time

2026-06-02 11:13-11:24 CST

## What The Previous RViz Report Proves

The previous report proves that RViz cannot create an OpenGL/GLX context in the current Codex execution session. The same session also fails `glxinfo -B` with `X_GLXCreateNewContext BadValue`.

This is a real failure for the Codex-controlled GUI path:

```text
DISPLAY=:0
XAUTHORITY=/run/user/1000/gdm/Xauthority
rviz2: Unable to create glx context
RenderingAPIException: Unable to create a suitable GLXContext
```

The recheck also showed that a minimal RViz config fails the same way, so the project RViz config is not the root cause.

## What The Previous RViz Report Does Not Prove

It does not prove that the normal Ubuntu desktop terminal cannot open RViz or Gazebo. The user reports other ROS2/Gazebo/RViz projects work on this same RTX 3090 machine. That evidence means the whole machine OpenGL stack should not be treated as globally unusable.

The previous report only covers the Codex process environment and its access to X11/GLX.

## Rechecked Environment

```text
Ubuntu: Ubuntu 22.04.5 LTS
ROS_DISTRO: humble
Gazebo Classic: /usr/bin/gazebo, version 11.10.2
ROS Gazebo packages: gazebo_ros, ros_gz_sim
```

Gazebo Classic and `gazebo_ros` are available, so the simulation path now uses Gazebo Classic launch files.

## Most Likely Causes

- Codex sandbox/process environment has incomplete or incompatible access to the desktop GLX context.
- Normal desktop terminal may still work; it must be tested by the user outside Codex.
- The existing RViz scripts did not force `LIBGL_ALWAYS_SOFTWARE`, `MESA_LOADER_DRIVER_OVERRIDE`, or `QT_XCB_GL_INTEGRATION`, so the failure was not caused by those script variables.
- The project previously had only fake topic smoke testing and did not include a Gazebo world, UAV model, or Gazebo simulation launch.

## Fix Strategy Applied

- Preserved the passing fake-topic smoke test.
- Added a desktop RViz script that keeps normal desktop `DISPLAY`, `XAUTHORITY`, and GLX behavior.
- Added a Gazebo Classic test world with corridor obstacles.
- Added a simple UAV URDF model for Gazebo visualization.
- Added a simulated OctoMap publisher aligned with the Gazebo world.
- Added a Gazebo smoke launch that provides `/odom` and `/octomap_binary` to the planner.
- Added Gazebo run scripts for headless, GUI, and Gazebo+RViz.
- Kept RViz/Gazebo GUI commands documented as normal Ubuntu desktop terminal commands, not Codex sandbox commands.

## Verification Results

Original fake smoke test still passes:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=239 clusters=1 path_points=8 expanded_nodes=8
```

Gazebo headless simulation launch was run in Codex. Gazebo server attempted GLX in this session, but the planner simulation input chain still passed:

```text
GAZEBO_SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
```

Codex GUI checks:

```text
rviz2: GLXContext failure
gzclient: X_GLXCreateContext BadValue
```

Because other projects reportedly open Gazebo/RViz from the normal desktop, GUI commands should be run from a normal Ubuntu desktop terminal.
