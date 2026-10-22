#!/bin/sh
# Keeps the arm's 7" screen on. Started at boot (post_start.~99.ui in post_startup.sh).
# - restarts the QNX display service (screen) if it is not running, using the config for the connected HDMI port
# - runs the dashboard and starts it again if it stops (a UI restart never moves the arm)
# Disable: touch /data/home/qnxuser/.no_ui      Stop now: slay -f armui.sh; slay -f uidash
trap '' HUP                      # keep running when started from an SSH session that then closes
HOME_DIR=/data/home/qnxuser
LOG=$HOME_DIR/armui.log
cd $HOME_DIR || exit 1
echo "$(date) armui.sh started" > $LOG
while [ ! -f $HOME_DIR/.no_ui ]; do
    if [ ! -e /dev/screen ]; then
        CFG=graphics-rpi5-hdmi1.conf
        if drm-detect-displays | grep -q -E "^display 2: .*, (connected|unknown)"; then CFG=graphics-rpi5-hdmi2.conf; fi
        echo "$(date) display service not running, starting it with $CFG" >> $LOG
        # nohid/libhiddi.so is a dummy: screen must not grab the gamepad (servotest needs it) - see tools/nohid
        on -d env LD_LIBRARY_PATH=$HOME_DIR/nohid screen -u 36:36 -c /usr/share/screen/$CFG > /dev/null 2>&1
        waitfor /dev/screen/ 15
        echo drop_privileges > /dev/screen/command
    fi
    echo "$(date) starting the dashboard" >> $LOG
    ./uidash 0 >> $LOG 2>&1
    echo "$(date) dashboard stopped (exit $?), restarting in 2 s" >> $LOG
    sleep 2
done
echo "$(date) .no_ui found, armui.sh exits" >> $LOG
