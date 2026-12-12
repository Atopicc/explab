# Environment

This checkout used Ubuntu 24.04.5 x86_64 and Python 3.12.16 from the bundled runtime. The system Python 3.12.3 lacks ensurepip. The host exposes an RTX 3060 Laptop GPU with 6 GiB and driver 620.73.04. The sandbox hides CUDA devices. Inspect runs/host.txt and runs/preflight.txt separately.

Use a Python 3.12 installation with venv and pip. Set PYTHON to the interpreter path when needed. Each lock is specific to this platform. Keep .rt separate.

```bash
scripts/preflight.sh
scripts/setup.sh cpu rt
scripts/setup.sh gpu rl
```

The first command pair for environments is sufficient for CPU and cloud replay. The RL environment includes Warp for the optional CUDA backend. Training uses the CPU PyTorch index. Dependencies are declared in each pyproject.toml. pip freeze results are under docs/*.lock. Initial installs used pip editable builds and separate Warp, wheel and setuptools installs. The consolidated installer uses those pins. It has not been re-tested from a blank machine.

Warp 1.20.1 was installed from PyPI and tested on the host. See [NVIDIA Warp](https://github.com/NVIDIA/warp). CPU geometry uses NumPy slab intersections against the same boxes used for Warp triangle generation. Open3D and system nvcc were not required. System packages and drivers were left unchanged.

ROS 2, Gazebo, colcon and PX4 were unavailable in the preflight. No ROS, Jetson or firmware compatibility claims are made. Preserve separate platform locks when those environments are provisioned.
