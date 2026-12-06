#!/bin/sh
# Build the ZG-204ZM bed occupancy firmware on Linux.
# Needs once: mkdir SDK_z && unzip tools/SDK_z.zip -d SDK_z && tar xjf tools/linux/tc32_gcc_v2.0.tar.bz2 -C tools/linux
set -e
SWVER=${SWVER:-_v0141}
make -s clean
make -s -j VERSION_BIN=$SWVER PROJECT_NAME=ZG204ZM_BED POJECT_DEF="-DBOARD=BOARD_ZG204ZM_BED" ZNAME="ZigbeeTLc:ZG-204ZM-bed" PYTHON=python3
ls -l bin/ZG204ZM_BED$SWVER.bin
