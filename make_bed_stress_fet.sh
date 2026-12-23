#!/bin/sh
# Radar stress test build with the test P-FET on pin 22 (PC2): mode 12 power-cycles the radar on a fault
# and goes on. NOT for normal use; needs the hardware mod. See README_BED.md.
set -e
SWVER=${SWVER:-_v0158}
make -s clean
make -s -j VERSION_BIN=$SWVER PROJECT_NAME=ZG204ZM_BED_STRESS_FET POJECT_DEF="-DBOARD=BOARD_ZG204ZM_BED -DRADAR_STRESS_TEST=1 -DRADAR_PWR_FET=1" ZNAME="ZigbeeTLc:ZG-204ZM-bed-FET" PYTHON=python3
ls -l bin/ZG204ZM_BED_STRESS_FET$SWVER.bin
