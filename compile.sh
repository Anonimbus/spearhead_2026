#!/bin/bash

set +e

if [[ "$1" == "clean" ]]; then
    rm -rf build
fi

mkdir -p build

cd build

cmake .. \
    -DCMAKE_TOOLCHAIN_FILE=../cmake/gcc-arm-none-eabi.cmake \
    -DCMAKE_BUILD_TYPE=Debug

make -j$(nproc)

cd ..