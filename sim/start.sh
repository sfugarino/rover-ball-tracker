#!/usr/bin/env bash
# Simulated skid-steer ArduRover (SITL) with the circle fence in fence.parm.
# MAVLink on tcp:127.0.0.1:5760.  Extra arguments are passed to ardurover.
#
# Needs a built ArduPilot checkout:  ./waf configure --board sitl && ./waf rover
# Override its location with ARDUPILOT=/path, and the working directory (saved
# parameters and logs) with SITL_DIR=/path.  Saved parameters take priority over
# fence.parm: delete $SITL_DIR/eeprom.bin after editing it.
set -euo pipefail

sim_dir="$(cd "$(dirname "$0")" && pwd)"
ardupilot="${ARDUPILOT:-$HOME/ardupilot}"
run_dir="${SITL_DIR:-$HOME/sitl-rover}"
defaults="$ardupilot/Tools/autotest/default_params"

mkdir -p "$run_dir"
cd "$run_dir"
exec "$ardupilot/build/sitl/bin/ardurover" --model rover-skid \
    --defaults "$defaults/rover.parm,$defaults/rover-skid.parm,$sim_dir/fence.parm" "$@"
