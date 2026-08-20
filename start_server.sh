#!/bin/bash
cd /home/robotis/bill_control
sudo kill $(pgrep -f "bill_control") 2>/dev/null
sleep 1
sudo screen -dmS bill ./bill_control
sleep 3
echo "=== Screen sessions ==="
screen -list
echo "=== Process check ==="
ps aux | grep bill_control | grep -v grep
echo "=== Log ==="
cat /tmp/bill_control.log 2>/dev/null || echo "(no log file - screen captures output)"
