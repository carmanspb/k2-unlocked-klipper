#!/bin/bash
# Build setup script for continuous integration testing.
# See ci-build.sh for the actual test steps.

# Stop script early on any error; check variables; be verbose
set -eux

MAIN_DIR=${PWD}
BUILD_DIR=${PWD}/ci_build
CACHE_DIR=${PWD}/ci_cache
mkdir -p ${BUILD_DIR} ${CACHE_DIR}


######################################################################
# Install system dependencies
######################################################################

echo -e "\n\n=============== Install system dependencies\n\n"
packages=(python3-dev libffi-dev build-essential gcc-avr avr-libc
          libnewlib-arm-none-eabi gcc-arm-none-eabi binutils-arm-none-eabi)
if [[ "${KLIPPER_CI_REUSE_VENV:-false}" != true ]]; then
    packages+=(virtualenv)
fi
missing=()
for package in "${packages[@]}"; do
    if [[ "$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null)" != installed ]]; then
        missing+=("$package")
    fi
done
if (( ${#missing[@]} )); then
    sudo apt-get update
    sudo apt-get install -y --no-install-recommends "${missing[@]}"
fi


######################################################################
# Install pru gcc
######################################################################

echo -e "\n\n=============== Install embedded pru gcc\n\n"
PRU_ARCHIVE="pru-elf-2024.05.amd64.tar.xz"
PRU_URL="https://github.com/dinuxbg/gnupru/releases/download/2024.05/${PRU_ARCHIVE}"

if [ ! -f ${CACHE_DIR}/${PRU_ARCHIVE} ]; then
    wget "${PRU_URL}" -O "${CACHE_DIR}/${PRU_ARCHIVE}"
fi
cd ${BUILD_DIR}
tar xJf ${CACHE_DIR}/${PRU_ARCHIVE}


######################################################################
# Install or1k toolchain
######################################################################

echo -e "\n\n=============== Install or1k toolchain\n\n"
OR1K_ARCHIVE="or1k-elf-12.0.1-20220210-20220304.tar.xz"
OR1K_REL="or1k-12.0.1-20220210-20220304"
OR1K_URL="https://github.com/openrisc/or1k-gcc/releases/download/${OR1K_REL}/${OR1K_ARCHIVE}"
if [ ! -f ${CACHE_DIR}/${OR1K_ARCHIVE} ]; then
    wget "${OR1K_URL}" -O "${CACHE_DIR}/${OR1K_ARCHIVE}"
fi
cd ${BUILD_DIR}
tar xJf ${CACHE_DIR}/${OR1K_ARCHIVE}


######################################################################
# Create python3 virtualenv environment
######################################################################

echo -e "\n\n=============== Install python3 virtualenv\n\n"
cd ${MAIN_DIR}
if [[ "${KLIPPER_CI_REUSE_VENV:-false}" == true ]]; then
    "${BUILD_DIR}/python-env/bin/python" -m pip check
else
    virtualenv -p python3 "${BUILD_DIR}/python-env"
    "${BUILD_DIR}/python-env/bin/pip" install -r "${MAIN_DIR}/scripts/klippy-requirements.txt"
    "${BUILD_DIR}/python-env/bin/pip" install -r "${MAIN_DIR}/scripts/tests-requirements.txt"
fi
