#!/usr/bin/env bash
# Downloads and builds the SmartNeedle system into a workspace:
#   1. Clones the repositories in smartneedle.repos (or updates them with --update).
#   2. Installs their system dependencies with rosdep (with --install-deps; needs sudo).
#   3. Builds the ROS 2 packages with colcon.
#   4. Writes smartneedle_setup.bash, which sets up a terminal to run the system.
#
# Needs ROS 2 Jazzy, git, vcstool (vcs) and colcon. Run ./build.sh --help for the options.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPOS_FILE="$SCRIPT_DIR/smartneedle.repos"
ROS_SETUP="/opt/ros/jazzy/setup.bash"

# ROS 2 packages to build, with everything they depend on. The rest of the repositories' packages
# are not needed (e.g. ros2_smartneedle_adapter, the OpenIGTLink bridge of FBGS-ROS2-pipeline).
ROS_PACKAGES=(smart_template_cpp fbg_shape_pipeline_cpp trajcontrol_cpp)

# Dependencies that the packages declare but do not use, and that rosdep cannot install:
#   warehouse_ros_mongo  smart_template_moveit_config: MoveIt's MongoDB storage, not released for Jazzy
#   urdfpy               smart_template_cpp: not used, and no rosdep key
#   srv_msgs             smart_template_interfaces: no such package
ROSDEP_SKIP_KEYS="warehouse_ros_mongo urdfpy srv_msgs"

# 3D Slicer module folders, relative to the workspace
SLICER_MODULE_PATHS=(
  slicer/SmartNeedleROS2-3DSlicer/SmartNeedleROS2
  slicer/ZFrameRegistration-ProstateTemplateBiopsy/ZFrameRegistrationScripted
)

WORKSPACE="$HOME/sn_build_ws"
UPDATE=0
INSTALL_DEPS=0
CLEAN=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Downloads and builds the SmartNeedle system.

Options:
  --workspace DIR   Workspace to download and build in (default: ~/sn_build_ws)
  --update          Pull the latest changes of the repositories that are already downloaded
  --install-deps    Install system dependencies with rosdep first (asks for the sudo password)
  --clean           Delete the previous build (build/, install/, log/) before building
  -h, --help        Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --workspace) WORKSPACE="$(realpath -m "$2")"; shift 2 ;;
    --update) UPDATE=1; shift ;;
    --install-deps) INSTALL_DEPS=1; shift ;;
    --clean) CLEAN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 1 ;;
  esac
done

step() { echo; echo "==== $*"; }
fail() { echo "Error: $*" >&2; exit 1; }

# ------------------------------------------------------------------ Tools
step "Checking tools"
[[ -f "$ROS_SETUP" ]] || fail "ROS 2 Jazzy is not installed ($ROS_SETUP not found)."
if [[ -n "$ROS_DISTRO" && "$ROS_DISTRO" != "jazzy" ]]; then
  fail "This terminal has ROS 2 $ROS_DISTRO sourced. Use a terminal without it, or with Jazzy."
fi
source "$ROS_SETUP"
for tool in git vcs colcon; do
  command -v "$tool" >/dev/null || fail "$tool is not installed. Install it with:
    sudo apt install git python3-vcstool python3-colcon-common-extensions"
done
if [[ $INSTALL_DEPS -eq 1 ]]; then
  command -v rosdep >/dev/null || fail "rosdep is not installed. Install it with: sudo apt install python3-rosdep"
fi
echo "Workspace: $WORKSPACE"

# ------------------------------------------------------------------ Download
step "Downloading repositories"
mkdir -p "$WORKSPACE"
# Repositories that are already there are left as they are
vcs import --input "$REPOS_FILE" --skip-existing "$WORKSPACE"
if [[ $UPDATE -eq 1 ]]; then
  step "Updating repositories"
  # A repository with uncommitted changes that conflict is reported and left as it is
  vcs pull "$WORKSPACE/src" "$WORKSPACE/slicer" || echo "Some repositories could not be updated (see above)."
fi

cd "$WORKSPACE"

# ------------------------------------------------------------------ Dependencies
if [[ $INSTALL_DEPS -eq 1 ]]; then
  step "Installing dependencies"
  mapfile -t PACKAGE_PATHS < <(colcon list --base-paths src --packages-up-to "${ROS_PACKAGES[@]}" --paths-only)
  [[ -d /etc/ros/rosdep/sources.list.d ]] || sudo rosdep init
  rosdep update --rosdistro jazzy
  rosdep install --from-paths "${PACKAGE_PATHS[@]}" --ignore-src --rosdistro jazzy -y --skip-keys "$ROSDEP_SKIP_KEYS"
fi

# ------------------------------------------------------------------ Build
if [[ $CLEAN -eq 1 ]]; then
  step "Deleting the previous build"
  rm -rf "$WORKSPACE/build" "$WORKSPACE/install" "$WORKSPACE/log"
fi
step "Building ROS 2 packages"
# Only src/: colcon would also take the Slicer repositories' CMakeLists.txt for packages
# --symlink-install: Python and launch files are used from src/, so editing them needs no rebuild.
# (colcon cannot switch between symlink and copy installs: use --clean to change it.)
colcon build --base-paths src --packages-up-to "${ROS_PACKAGES[@]}" --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

# ------------------------------------------------------------------ Environment
step "Writing smartneedle_setup.bash"
MODULE_PATHS=""
for path in "${SLICER_MODULE_PATHS[@]}"; do
  [[ -d "$WORKSPACE/$path" ]] || fail "Slicer module folder not found: $WORKSPACE/$path"
  MODULE_PATHS+="${MODULE_PATHS:+:}$WORKSPACE/$path"
done
cat > "$WORKSPACE/smartneedle_setup.bash" <<EOF
# Generated by SmartNeedle-bringup/build.sh. Sets up a terminal to run the SmartNeedle system:
#   source $WORKSPACE/smartneedle_setup.bash
source "$ROS_SETUP"
source "$WORKSPACE/install/setup.bash"
export SMARTNEEDLE_WORKSPACE="$WORKSPACE"
# 3D Slicer module folders, for Slicer's --additional-module-paths (separated by :)
export SMARTNEEDLE_SLICER_MODULE_PATHS="$MODULE_PATHS"
EOF

step "Done"
cat <<EOF
To run the system, set up each terminal with:
    source $WORKSPACE/smartneedle_setup.bash

3D Slicer modules (add them to Slicer's module paths):
$(printf '    %s\n' "${SLICER_MODULE_PATHS[@]/#/$WORKSPACE/}")
EOF
