# SmartNeedle-bringup

Downloads, builds and launches the SmartNeedle system: the SmartTemplate robot, the shape-sensing
needle (FBGS), needle trajectory control and the 3D Slicer modules.

| Repository | What it is | Built with |
|---|---|---|
| [FBGS-ROS2-pipeline](https://github.com/franklinwk/FBGS-ROS2-pipeline) | Needle shape from the FBG interrogator | colcon |
| [ros2_smart_template_cpp](https://github.com/franklinwk/ros2_smart_template_cpp) | SmartTemplate robot | colcon |
| [ros2_trajcontrol_cpp](https://github.com/franklinwk/ros2_trajcontrol_cpp) | Needle insertion with corrections from the needle tip | colcon |
| [SmartNeedleROS2-3DSlicer](https://github.com/franklinwk/SmartNeedleROS2-3DSlicer) | 3D Slicer module: robot, registration, needle, trajectory | none (Python) |
| [ZFrameRegistration-ProstateTemplateBiopsy](https://github.com/SmartNeedle/ZFrameRegistration-ProstateTemplateBiopsy) | Z-frame registration, used by the Slicer module | none (Python) |

The repositories and their branches are listed in [smartneedle.repos](smartneedle.repos).

## Requirements

- Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)
- git, vcstool and colcon:
  ```bash
  sudo apt install git python3-vcstool python3-colcon-common-extensions python3-rosdep
  ```
- To use the Slicer modules: 3D Slicer with [SlicerROS2](https://github.com/rosmed/slicer_ros2_module),
  built against ROS 2 Jazzy

## Build

```bash
./build.sh --install-deps   # the first time: also installs the system dependencies (asks for sudo)
./build.sh                  # afterwards
./build.sh --update         # pull the latest changes of all repositories, then build
```

The repositories are downloaded into the workspace `~/sn_build_ws` (ROS 2 packages in `src/`, Slicer
modules in `slicer/`), or into another folder with `--workspace DIR`. Repositories that are already
there, as folders or as links to your own clones, are left as they are, so local changes in them are
kept. `./build.sh --help` lists all options.

## Run

### SmartNeedle Launcher

```bash
./smartneedle_launcher.py
```

A window (PyQt5: `sudo apt install python3-pyqt5`) that starts and stops each part of the system,
with its options, and shows each part's output in its own tab:

| Part | Runs | Options |
|---|---|---|
| 3D Slicer (SlicerROS2) | `ros2 run slicer_ros2_module slicer`, with the SmartNeedle Slicer modules | |
| SmartTemplate Robot | `smart_template_cpp robot.launch.py` | needle type (smartneedle), Z-frame config (new), simulated hardware, robot GUI |
| Simulated FBG Needle | `mock_fbg_stream_server_reactive.py` or `mock_fbg_stream_server.py` | stream, bending strength (reactive) |
| FBG Shape Pipeline | `fbg_shape_pipeline_cpp fbg_shape_pipeline.launch.py` | interrogator address and port, reconstruction mode |
| Trajectory Control | `trajcontrol_cpp trajcontrol.launch.py` | insertion step |

- **Start All** starts every part; uncheck *Simulated FBG Needle* to use the real needle. **Stop**
  sends Ctrl+C to all of a part's processes (then stronger signals if needed).
- 3D Slicer is only launched: close it from its own window. Stop All leaves it open, and so does
  closing the launcher. Its output is also in `~/.cache/smartneedle_launcher/slicer.log`.
- **Settings**: the workspace (`~/sn_build_ws`), the SlicerROS2 install folder
  (`~/slicer_ros2/slicer_ros2_module/install`) and the ROS domain ID for every part. **Build** runs
  `build.sh` on the workspace.
- With the simulated needle, set *Reconstruction* to `legacy`: it reproduces the simulated shape
  exactly (`spatial` is a model fitted to the real needle).
- The options are remembered for the next time.

### In a terminal

Set up each terminal with:

```bash
source ~/sn_build_ws/smartneedle_setup.bash
```

It sources ROS 2 and the workspace, and sets `SMARTNEEDLE_SLICER_MODULE_PATHS` to the Slicer module
folders, for Slicer's `--additional-module-paths`.
