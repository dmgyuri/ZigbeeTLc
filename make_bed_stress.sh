#!/bin/sh
# Radar stress test build (NOT for normal use): switches the radar's verification settings on/off every
# 30 s until the radar stops answering, then stops and flashes the LED every 10 s. See README_BED.md.
set -e
SWVER=${SWVER:-_v0153}
make -s clean
make -s -j VERSION_BIN=$SWVER PROJECT_NAME=ZG204ZM_BED_STRESS POJECT_DEF="-DBOARD=BOARD_ZG204ZM_BED -DRADAR_STRESS_TEST=1" ZNAME="ZigbeeTLc:ZG-204ZM-bed-STRESS" PYTHON=python3
ls -l bin/ZG204ZM_BED_STRESS$SWVER.bin
