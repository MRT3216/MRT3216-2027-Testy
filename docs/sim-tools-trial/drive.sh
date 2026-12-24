#!/bin/bash
# usage: drive.sh <robot dir> <wpilib-simulator dist/cli.mjs> <log.wpilog>
export AW_SIM_SMOKE=1 TRIAL_LOG=$3
W="timeout 10 node $2"; cd $1; rm -f $3
./gradlew run --console=plain >$3.txt 2>&1 &
for i in $(seq 90); do grep -q "startup complete\|FAILED" $3.txt && break; sleep 1; done; sleep 3
$W status | head -4; echo "status exit ${PIPESTATUS[0]}"
$W enable --mode teleoperated; $W joystick 0 --axes 0,-0.5,0,0,0,0 --buttons 0,0,0,0,0,0,0,0,0,0 --povs centered
sleep 3; $W joystick 0 --axes 0,0,0,0,0,0 --buttons 0,0,0,0,0,0,0,0,0,0 --povs centered; sleep 1; $W disable; sleep 1
$W enable --mode autonomous; sleep 6; $W disable; sleep 1
P=$(pgrep -f "frc[.]robot[.]Main"); echo "sim pid $P"; kill -TERM $P; wait; ls -la $3
