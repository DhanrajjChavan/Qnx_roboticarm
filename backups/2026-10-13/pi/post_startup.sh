#!/bin/sh

# Configure locations of PAM files.  Note, pamconf must end with a slash
setconf pamlib /system/lib/dll/pam
setconf pamconf /system/etc/pam/

# local/snippets/post_start.custom
# Commands executed from post_startup.sh. Executed at the end of system startup whether slm is in use
# or not
#
# To allow resource managers to be run properly with and without security policies, command lines
# should be written in one of the following forms:
#
#     START(resmgr_t) resmgr DROPROOT(resmgr_uid)
#     STARTU(resmgr_t, resmgr_uid) resmgr
# Where resmgr_t is the security type name (arbitrary but usually the name of the resmgr with _t appended),
# and resmgr_uid is the id to use for both uid and gid.  DROPROOT is used only in cases where the
# resource manager supports a -U option for switching to non-root.
# post_start.~10.hardware
# Start basic HW functionality

echo '---> Starting USB...'
/proc/boot/usb_start.sh
# devb-umass mem name=below1G blk memory=below1G cam pnp
usblauncher_otg -0 -l

io-hid -dusb
waitfor /dev/io-hid/io-hid
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/io-hid/io-hid failed.'
fi

echo '---> Starting I2C bus...'
on -u 0:525 i2c-bcm2711 -p0xfe205000 --b100000 --u0
waitfor /dev/i2c0
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/i2c0 failed.'
fi
on -u 0:525 i2c-bcm2711 -p0xfe804000 --b100000 --u1
waitfor /dev/i2c1
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/i2c1 failed.'
fi

echo "---> Starting SPI master driver ..."
on -u 0:524 spi-bcm2711 -c /system/etc/config/spi/spi.conf
waitfor /dev/io-spi
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/io-spi failed.'
fi

# post_start.~15.networking
# Start or adjust any networking required
. /data/var/etc/settings/network

ip6addrctl install /system/etc/ip6addrctl.conf

if [ ! -z "$IP_ADDR" ] && [ ! "$IP_ADDR" = "dhcp" ]; then
  # Using a static IP so dhcp won't automatically start mdnsd for us
  mdnsd
  on -d -u 50:50  dns-sd -R "XYZ" _airplay._tcp local 500x >/dev/null
fi

# set the host name based on the network settings
if [ ! -z "$HOSTNAME" ]; then
  setconf _CS_HOSTNAME $HOSTNAME
  hostname $HOSTNAME
fi
# post_start.~19.fonts
# Update the font cache on boot when necessary
 
# update the font cache
if [ ! -e /var/cache/fontconfig/CACHEDIR.TAG ]; then
   FONTCONFIG_FILE=/etc/fonts/fonts.conf fc-cache &
fi
# post_start.~20.graphics
# Start screen and the graphics stack

chown 36 /dev/io-hid/io-hid

echo '---> Starting DRM...'
drm-rpi5 -u 36:36
waitfor /dev/dri/card0 15
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/dri/card0 failed.'
fi
waitfor /dev/dri/card1 15
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/dri/card1 failed.'
fi

# Detect how many displays are present.
# Screen needs to be configured with the correct number of displays
# as it won't always detect them properly.
_dispReport=$(drm-detect-displays | grep -E "^display .*, (connected|unknown)")
case "$_dispReport" in
    *"display 1"*)
        case "$_dispReport" in
            *"display 2"*)
                _screenCfg="graphics-rpi5-2xhdmi.conf"
                ;;
            *)
                _screenCfg="graphics-rpi5-hdmi1.conf"
                ;;
        esac
        ;;
    *"display 2"*)
        _screenCfg="graphics-rpi5-hdmi2.conf"
        ;;
    *)
        echo "WARNING: Unable to detect a display. Assuming one plugged into HDMI0"
        _screenCfg="graphics-rpi5-hdmi1.conf"
esac

echo '---> Starting Screen...'
time screen -u 36:36 -c /usr/share/screen/${_screenCfg} >/dev/null 2>&1

time waitfor /dev/screen/ 15
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/screen failed.'
fi

echo '---> Dropping drm privileges'
echo drop_privileges > /dev/dri/qnxcommand
echo '---> Dropping screen privileges'
echo drop_privileges > /dev/screen/command
# post_start.~21.mtouch
# Start mtouch (touch-screen) input support

if [ -d /dev/screen ]; then
   echo '---> Starting touch drivers...'
   # disabled so gamepads are not claimed as touch input
   #   mtouch -c /system/etc/system/config/mtouch.conf -r
   :
fi

# post_start.~23.rpi_resmgrs
# Start the RPI specific resmgrs that depend on screen's VCIO interface

echo '---> Starting RPi drivers...'
rpi_mbox -U 523:523 &
waitfor /dev/mailbox
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/mailbox failed.'
fi

rpi_gpio -u 522:522 &
waitfor /dev/gpio
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/gpio failed.'
fi

rpi_thermal &
waitfor /dev/thermal
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/thermal failed.'
fi
# post_start.~25.io-snd
# Start io-snd

#######################################################################
## io-snd startup
#######################################################################
echo '---> Starting Audio io-snd driver...'
io-snd -c /system/etc/system/config/sound/io_snd.conf
# post_start.~30.sensor_framework
# Start sensor framework

echo '---> Starting camera support...'
# Set GPIO  for CSI2 cameras
gpio-bcm2711 set 44 a1 # Set pin 44 to SDA0
gpio-bcm2711 set 45 a1 # Set pin 45 to SCL0

gpio-bcm2711 set 0 ip pd # Pull down pin 0
gpio-bcm2711 set 1 ip pd # Pull down pin 1

# Start VCHIQ and VCSM modules for ISP debayering
bcm-rpi4-vchiq &
waitfor /dev/vchiq
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/vchiq failed.'
fi
bcm-rpi4-vcsm &
waitfor /dev/vcsm
if [ $? -ne 0 ]; then
    echo '---> waitfor /dev/vcsm failed.'
fi

if [ -d /dev/screen ]; then
    echo '---> Starting sensor framework...'

    # There can only be 1 instance of sensor simultaneously.
    # Starting the service with a default configuration for the target device.
    sensor -U 521:521 -b external -r /data/share/sensor -c /etc/config/sensor/sensor_rpi4.conf

    waitfor /dev/sensor/camera1
    if [ $? -ne 0 ]; then
        echo '---> waitfor /dev/sensor/camera1 failed.'
    fi
    waitfor /dev/sensor/camera2
    if [ $? -ne 0 ]; then
        echo '---> waitfor /dev/sensor/camera2 failed.'
    fi
    waitfor /dev/sensor/camera3
    if [ $? -ne 0 ]; then
        echo '---> waitfor /dev/sensor/camera3 failed.'
    fi
else 
    echo '---> Error Screen not available.  Sensor framework will not be started.'
fi

# post_start.~96.multimedia
# Start the mm-renderer process for multimedia playback

mm-renderer -C /etc/mm/mm-renderer.conf

if [ ! -d /dev/mm-renderer ]; then
    echo ""
    echo "ERROR: Failed to launch mm-renderer. No multimedia playback will be available."
    echo ""
fi
# post_start.~97.vncserv
# Start the vncserv process to enable VNC connections
#   - Server will be available once the device has an IP address.
#   - The device IP address will also be the server address.

# setup default passwd file if not already setup.
if [ ! -f /etc/passwd.vncserv ]; then
    echo "Generating VNC server password file"
    vncserv -password=qnxuser
fi

vncserv -display=1 -auth

# post_start.~98.wifi (added for the robot arm: join the saved Wi-Fi network at every boot)
# Network list lives in /data/var/etc/settings/arm_wifi.conf (root only; the system overwrites wpa_supplicant.conf from /boot each boot). Driver must be qwdi.
if ifconfig bcm0 >/dev/null 2>&1; then
    echo "---> Starting Wi-Fi (wpa_supplicant on bcm0)..."
    slay -f wpa_supplicant-2.11 2>/dev/null; sleep 1
    ifconfig bcm0 down; sleep 1; ifconfig bcm0 up; sleep 2     # reset the radio, otherwise it scans but never associates
    rm -f /var/run/wpa_supplicant/bcm0
    wpa_supplicant-2.11 -B -D qwdi -i bcm0 -c /data/var/etc/settings/arm_wifi.conf
    dhcpcd >/dev/null 2>&1 &      # all interfaces (cable + Wi-Fi); a bcm0-only daemon left the cable without an address
fi

echo Process count:`pidin arg | wc -l`

exit 0
