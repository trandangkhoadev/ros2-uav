#!/bin/bash
set -e

# Get current script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
REPO_DIR="${SCRIPT_DIR}/Micro-XRCE-DDS-Agent"

echo "=== 1. Cloning Micro-XRCE-DDS-Agent repository ==="
if [ ! -d "${REPO_DIR}" ]; then
    git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${REPO_DIR}"
fi
cd "${REPO_DIR}"
git fetch --all --tags
git checkout -f v2.4.3
rm -rf build # Clean up previous failed build state


echo "=== 2. Creating build directory ==="
mkdir -p "${REPO_DIR}/build"
cd "${REPO_DIR}/build"

echo "=== 3. Running CMake ==="
# Configure to install locally in the non_ros2/install directory
cmake -DCMAKE_INSTALL_PREFIX="${SCRIPT_DIR}/install" ..

echo "=== 4. Building with make ==="
make -j$(nproc)

echo "=== 5. Installing locally ==="
make install

echo "=== Build completed successfully! ==="
echo "The binary is located at: ${SCRIPT_DIR}/install/bin/MicroXRCEAgent"
echo "Or in the build folder: ${REPO_DIR}/build/MicroXRCEAgent"
