#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.deps"
[[ -d agent ]] || git clone --depth 1 --branch v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git agent
test "$(git -C agent rev-parse HEAD)" = 73622810d984349b80bbac0ef55fc0b694d62222
export PATH="$PWD/ros2plan/bin:$PATH"
cmake --fresh -S agent -B agent-build -G Ninja -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_PREFIX_PATH="$PWD/jazzy" -DUAGENT_SUPERBUILD=OFF -DUAGENT_P2P_PROFILE=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON -DUAGENT_LOGGER_PROFILE=OFF -DCMAKE_INSTALL_PREFIX="$PWD/dds" -DCMAKE_INSTALL_RPATH="$PWD/dds/lib;$PWD/jazzy/lib"
cmake --build agent-build -j2
cmake --install agent-build
