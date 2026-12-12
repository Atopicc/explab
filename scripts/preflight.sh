#!/bin/bash
for command in 'cat /etc/os-release' 'uname -m' 'systemd-detect-virt' 'python3 -V' 'df -h .' 'free -h' 'nvidia-smi' 'nvcc --version' 'ros2 --help' 'gz --versions' 'git --version'; do
 echo "$command"
 $command || echo "unavailable or negative ($?)"
done
echo "ROS_DISTRO=${ROS_DISTRO:-unavailable}"
if grep -qi microsoft /proc/version; then echo WSL; elif ! systemd-detect-virt; then echo "likely native"; fi
if test -f /etc/nv_tegra_release; then cat /etc/nv_tegra_release; fi
find "$HOME" -maxdepth 4 -name PX4-Autopilot
