#!/usr/bin/env bash
# Checks, inside a throwaway container, that a ROS package resolves through rosdep and is installable and
# visible to ros2 on one distro. Prints the rosdep key, the prefix and the installed deb versions.
# Usage: scripts/probe-ros-package.sh <jazzy|lyrical> <ros_package> [extra_deb_suffix ...]
#   e.g. scripts/probe-ros-package.sh lyrical opennav_docking nav2_msgs nav2_ros_common
# One container, limited to 2 CPUs. Nothing is written to the working tree.
set -euo pipefail

DISTRO="${1:?distro (jazzy|lyrical)}"; PKG="${2:?ros package}"; shift 2
case "$DISTRO" in jazzy) IMAGE="${ROS_IMAGE:-ros:jazzy-ros-base}";; lyrical) IMAGE="${ROS_IMAGE:-ros:lyrical-ros-base}";; *) echo "unknown distro" >&2; exit 2;; esac

deb() { echo "ros-$DISTRO-${1//_/-}"; }
DEBS="$(deb "$PKG")"; for extra in "$@"; do DEBS="$DEBS $(deb "$extra")"; done

docker run --rm --cpus=2 -e DISTRO="$DISTRO" -e PKG="$PKG" -e DEBS="$DEBS" "$IMAGE" bash -c '
  set -e
  apt-get update -qq
  [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init >/dev/null
  rosdep update --rosdistro "$DISTRO" >/dev/null
  echo "rosdep: $PKG -> $(rosdep resolve "$PKG" --rosdistro "$DISTRO" | tail -1)"
  apt-get install -y -qq --no-install-recommends $DEBS >/tmp/apt.log 2>&1 || { tail -5 /tmp/apt.log; exit 3; }
  source /opt/ros/"$DISTRO"/setup.bash
  echo "prefix: $(ros2 pkg prefix "$PKG")"
  dpkg-query -W -f="\${Package} \${Version}\n" $DEBS
'
