#!/bin/bash
# Test script for continuous integration.

# Stop script early on any error; check variables
set -eu

# Paths to tools installed by ci-install.sh
MAIN_DIR=${PWD}
BUILD_DIR=${PWD}/ci_build
export PATH=${BUILD_DIR}/pru-elf/bin:${PATH}
export PATH=${BUILD_DIR}/or1k-elf/bin:${PATH}
PYTHON=${BUILD_DIR}/python-env/bin/python


######################################################################
# Section grouping output message helpers
######################################################################

start_test()
{
    echo "::group::=============== $1 $2"
    set -x
}

finish_test()
{
    set +x
    echo "=============== Finished $2"
    echo "::endgroup::"
}


######################################################################
# Check for whitespace errors
######################################################################

start_test check_whitespace "Check whitespace"
./scripts/check_whitespace.sh
finish_test check_whitespace "Check whitespace"


######################################################################
# Run compile tests for several different MCU types
######################################################################

DICTDIR=${BUILD_DIR}/dict
mkdir -p ${DICTDIR}

for TARGET in test/configs/*.config ; do
    start_test mcu_compile "$TARGET"
    make clean
    make distclean
    unset CC
    cp ${TARGET} .config
    make olddefconfig
    make V=1
    size out/*.elf
    ./scripts/check-software-div.sh .config out/*.elf
    finish_test mcu_compile "$TARGET"
    cp out/klipper.dict ${DICTDIR}/$(basename ${TARGET} .config).dict
done


######################################################################
# Verify klippy host software
######################################################################

start_test klippy "Test klippy import (Python3)"
$PYTHON klippy/klippy.py --import-test
finish_test klippy "Test klippy import (Python3)"

start_test k2 "Test K2 host extensions (Python3)"
$PYTHON -m unittest discover -s test/k2 -v
export K2_KLIPPY_SOURCE="$PWD/klippy"
$PYTHON test/hardware_bus/test_cfs_lifecycle_client.py
$PYTHON test/hardware_bus/test_motor_client.py
$PYTHON test/hardware_bus/test_motor_native_client.py
finish_test k2 "Test K2 host extensions (Python3)"

start_test klippy "Test invoke klippy (Python3)"
TESTS=()
for TEST in test/klippy/*.test; do
    if [ "$TEST" != test/klippy/printers.test ]; then
        TESTS+=("$TEST")
    fi
done
$PYTHON scripts/test_klippy.py -d "${DICTDIR}" "${TESTS[@]}"
finish_test klippy "Test invoke klippy (Python3)"
