# RViz GLX Diagnosis Report

## 1. Test Time

2026-06-02 10:58-11:03 CST

## 2. Display Environment

```text
DISPLAY=:0
XDG_SESSION_TYPE=x11
WAYLAND_DISPLAY=
QT_QPA_PLATFORM=
LIBGL_ALWAYS_SOFTWARE=
```

Session information:

```text
loginctl list-sessions:
SESSION UID USER SEAT TTY
1       1000 nuaa seat0 tty2
```

X11 information:

```text
X.Org version: 1.21.1.4
GLX extension: present
NV-CONTROL and NV-GLX extensions: present
xhost: access control disabled, localuser nuaa allowed
```

## 3. OpenGL / GLX Result

`glxinfo -B` failed:

```text
X Error of failed request: BadValue (integer parameter out of range for operation)
Major opcode of failed request: 152 (GLX)
Minor opcode of failed request: 24 (X_GLXCreateNewContext)
Value in failed request: 0x0
name of display: :0
```

Because `glxinfo -B` cannot create a GLX context, OpenGL vendor, renderer, and version cannot be queried in this session.

## 4. GPU And Kernel Modules

Detected GPU:

```text
NVIDIA Corporation GA102 [GeForce RTX 3090]
```

Loaded modules:

```text
nvidia_uvm
nvidia_drm
nvidia_modeset
nvidia
```

## 5. Mesa Packages

Installed:

```text
mesa-utils
libgl1-mesa-dri
libglx-mesa0
mesa-vulkan-drivers
libglu1-mesa
```

Attempted apt install:

```text
sudo: /etc/sudo.conf is owned by uid 65534, should be 0
sudo: The "no new privileges" flag is set, which prevents sudo from running as root.
```

The needed Mesa packages are already present; sudo is not available in the current sandbox.

## 6. RViz Startup Attempts

Initial direct `rviz2` without `ROS_LOG_DIR` failed before GLX:

```text
Failed opening file /home/nuaa/.ros/log/rviz2_...log for writing: read-only file system
```

With `ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros`, all RViz modes reached the same GLX failure:

### Default

```text
Unable to create glx context
Failed to create an OpenGL context. BadValue
RenderingAPIException: Unable to create a suitable GLXContext
```

### Software Rendering

```bash
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

Result: same GLXContext failure.

### Qt xcb

```bash
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

Result: same GLXContext failure.

### Disable MIT-SHM

```bash
export QT_X11_NO_MITSHM=1
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

Result: same GLXContext failure.

### llvmpipe

```bash
export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
rviz2
```

Result: same GLXContext failure.

## 7. Root Cause

The planner and ROS graph are not the cause. The failure occurs before RViz can render, and `glxinfo` also fails to create a GLX context. The current X11/GLX display stack cannot create an OpenGL context even though X11 and GLX extensions are advertised.

Most likely causes:

- Remote/virtual desktop session exposing X11 but not a working GLX context.
- NVIDIA X server / GLX driver mismatch or broken OpenGL configuration.
- Sandbox/display namespace preventing proper GLX context creation.

## 8. Can RViz Open On This Machine?

Not in the current checked session. RViz starts as a process but cannot create a GLX/OpenGL render context.

## 9. Recommended Fixes

Try outside the sandbox or from the physical Ubuntu desktop session:

```bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
glxinfo -B
rviz2
```

If still failing:

- Use the local physical monitor session instead of SSH/X forwarding.
- Use a remote desktop that supports OpenGL, such as NoMachine or a properly configured VNC/VirtualGL setup.
- Check NVIDIA driver and GLX consistency with `nvidia-smi`, `glxinfo -B`, and Xorg logs.
- If using a VM, enable 3D acceleration and install matching guest drivers.
- Replay rosbag2 on another Ubuntu 22.04 + ROS2 Humble machine with working OpenGL.

## 10. Headless Alternatives Provided

Added:

```text
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_smoke_test_plot.py
```

Generated outputs:

```text
/home/nuaa/ZHY/3DPlanner/reports/global_path.csv
/home/nuaa/ZHY/3DPlanner/reports/smoothed_path.csv
/home/nuaa/ZHY/3DPlanner/reports/waypoint.csv
/home/nuaa/ZHY/3DPlanner/reports/exploration_goal.csv
/home/nuaa/ZHY/3DPlanner/reports/planner_path_summary.json
/home/nuaa/ZHY/3DPlanner/reports/planner_path_summary.yaml
/home/nuaa/ZHY/3DPlanner/reports/planner_path_plot.png
```

Exporter verification:

```text
EXPORT_SMOKE_TEST_PLOT_PASS
```

## 11. Final Recommended Commands

Verify algorithm:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

Try RViz:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test_with_rviz.sh
```

Export headless plot:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_smoke_test_plot.py
```

Record rosbag2:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p /home/nuaa/ZHY/3DPlanner/reports/bags
ros2 bag record -o /home/nuaa/ZHY/3DPlanner/reports/bags/uav_frontier_smoke \
  /odom /octomap_binary /planner_status /exploration_goal \
  /global_path /smoothed_path /way_point \
  /frontier_markers /planner_debug_markers
```

Planner only for real mapping:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_planner_only.sh
```
