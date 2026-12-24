#!/bin/sh
# Bed firmware for units with the radar P-FET mod (gate on pin 22 = PC2, active LOW, gate pull-up >= 1 MOhm):
# a deaf radar, or one without "RUN" after a configuration, is power-cycled. See README_BED.md.
set -e
SWVER=${SWVER:-_v0156}
make -s clean
make -s -j VERSION_BIN=$SWVER PROJECT_NAME=ZG204ZM_BED_FET POJECT_DEF="-DBOARD=BOARD_ZG204ZM_BED -DRADAR_PWR_FET=1" ZNAME="ZigbeeTLc:ZG-204ZM-bed-FET" PYTHON=python3
ls -l bin/ZG204ZM_BED_FET$SWVER.bin
