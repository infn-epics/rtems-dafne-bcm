#!/bin/sh
# Host tests of the core, with the address and undefined sanitizers
set -e
cd "$(dirname "$0")/.."
mkdir -p build
${CXX:-c++} -std=c++11 -Wall -Wextra -g -fsanitize=address,undefined -IbcmSup \
    tests/test_core.cpp bcmSup/bcmCore.cpp bcmSup/bcmSim.cpp bcmSup/ntpModel.cpp -o build/test_core
build/test_core tests/data
