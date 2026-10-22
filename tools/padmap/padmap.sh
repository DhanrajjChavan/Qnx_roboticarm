#!/bin/sh
# Guided pad mapping test: stops the arm program, runs padmap, then restarts the arm program.
slay servotest 2>/dev/null
sleep 2
cd /data/home/qnxuser
./padmap
echo
echo "Restarting the arm controller..."
on -d sh -c "cd /data/home/qnxuser; mv -f servotest.log servotest.log.old; exec ./servotest -g -b > servotest.log 2>&1 < /dev/null"
sleep 2
echo "Controller restarted. You can close this terminal."
