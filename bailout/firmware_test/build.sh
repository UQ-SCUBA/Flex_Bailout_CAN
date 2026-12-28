#!/bin/sh
# usage: build.sh <path to patched Firmware folder> <output exe>
F=$1; I="-Istubs -I$F/include -I$F/src/divecan/include -I$F/src"
SRC="$F/src/runtime_settings.c $F/src/divecan/uds/uds_settings.c"
set -e
gcc -std=gnu2x -Wall -Wextra -O2 -Wno-unused-variable -Wno-unused-const-variable -include config_tecme.h $I test_tecme.c $F/src/bailout_standby.c $F/src/bailout_standby_service.c $SRC $F/src/ppo2_control_math.c -static -lm -o "$2"
# The option switched off must still compile, as for the other versions.
for f in $SRC; do gcc -std=gnu2x -Wall -Wextra -Wno-unused-variable -Wno-unused-const-variable -DNO_STANDBY -include config_tecme.h $I -c "$f" -o /dev/null; done
echo "builds with the option on and off"
