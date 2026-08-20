#!/bin/bash
# start_services.sh - Start Bill's camera and control server
# Called via: echo PASSWORD | sudo -S bash ~/bill_control/start_services.sh

# Kill existing processes (use -9 to force, processes may be owned by root)
killdemo all 2>/dev/null || true
killall -9 bill_control 2>/dev/null || true
killall -9 python 2>/dev/null || true
fuser -k /dev/ttyUSB0 2>/dev/null || true
sleep 2

cd /home/robotis/bill_control

# Start camera streamer in background
nohup python cam_stream.py > /tmp/cam_stream.log 2>&1 < /dev/null &
sleep 2

# Start control server in background
nohup ./bill_control > /tmp/bill_control.log 2>&1 < /dev/null &
sleep 4

# Report status with parseable markers
if pgrep -x bill_control > /dev/null; then
    echo "SERVER_STATUS=OK"
else
    echo "SERVER_STATUS=FAIL"
    echo "--- server log ---"
    tail -30 /tmp/bill_control.log 2>/dev/null || echo "(no log)"
    echo "--- end log ---"
fi

if pgrep -f cam_stream > /dev/null; then
    echo "CAMERA_STATUS=OK"
else
    echo "CAMERA_STATUS=FAIL"
    echo "--- camera log ---"
    tail -20 /tmp/cam_stream.log 2>/dev/null || echo "(no log)"
    echo "--- end log ---"
fi
