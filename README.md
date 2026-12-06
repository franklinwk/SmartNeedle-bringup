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

Set up each terminal with:

```bash
source ~/sn_build_ws/smartneedle_setup.bash
```

It sources ROS 2 and the workspace, and sets `SMARTNEEDLE_SLICER_MODULE_PATHS` to the Slicer module
folders, for Slicer's `--additional-module-paths`.
