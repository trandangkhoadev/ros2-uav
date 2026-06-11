#!/bin/bash

# Get the script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
BINARY="${SCRIPT_DIR}/install/bin/MicroXRCEAgent"
LIB_DIR="${SCRIPT_DIR}/install/lib"

if [ ! -f "${BINARY}" ]; then
    echo "Error: MicroXRCEAgent binary not found at ${BINARY}."
    echo "Please build it first by running: ./build_agent.sh"
    exit 1
fi

# Export LD_LIBRARY_PATH so dynamic linker can find libmicroxrcedds_agent.so
export LD_LIBRARY_PATH="${LIB_DIR}:${LD_LIBRARY_PATH}"

# Execute MicroXRCEAgent passing all incoming arguments
exec "${BINARY}" "$@"
