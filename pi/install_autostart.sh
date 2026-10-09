#!/bin/bash
# Autostart auf dem Orange Pi 5 Pro einrichten:  sudo ./install_autostart.sh
#   ros-master       roscore
#   slamware-bridge  slamware_ros_bridge, danach "systemctl restart slamwared"
#   mower            mower_base_node + teleop_node
#   slamkit-autoload zuletzt benutzte Karte laden + relokalisieren (nach jedem Bridge-Start)
#   mower-planner    Mähplaner-Webserver :8080 (ersetzt den crontab-@reboot-Eintrag)
# Logs: journalctl -u <name> -f      Status: systemctl status ros-master slamware-bridge mower mower-planner
set -e
[ "$(id -u)" = 0 ] || { echo "Bitte mit sudo starten"; exit 1; }
DIR=$(cd "$(dirname "$0")" && pwd)/systemd
USER_NAME=${SUDO_USER:-orangepi}
UNITS="ros-master slamware-bridge slamkit-autoload mower mower-planner"

# alten Autostart des Planers (crontab @reboot) entfernen und laufende Instanz beenden
crontab -u "$USER_NAME" -l 2>/dev/null | grep -v 'start_planner.sh' | crontab -u "$USER_NAME" - || true
for p in $(pgrep -f '^/usr/bin/python3 server.py 8080'); do kill "$p"; done

# von Hand gestartete ROS-Prozesse beenden, sonst laufen sie doppelt
for p in $(pgrep -f '[r]oslaunch|[r]osmaster|[r]oscore'); do kill "$p" 2>/dev/null || true; done
sleep 2

# lidar_sleep_node darf genau diese Dienste ohne Passwort stoppen/starten (Lidar-Schlaf in der Station)
cat > /etc/sudoers.d/mower-lidar-sleep <<EOS
$USER_NAME ALL=(root) NOPASSWD: /bin/systemctl start slamware-bridge, /bin/systemctl stop slamware-bridge, /bin/systemctl stop slamwared, /usr/bin/systemctl start slamware-bridge, /usr/bin/systemctl stop slamware-bridge, /usr/bin/systemctl stop slamwared
EOS
chmod 440 /etc/sudoers.d/mower-lidar-sleep
visudo -cf /etc/sudoers.d/mower-lidar-sleep || { rm -f /etc/sudoers.d/mower-lidar-sleep; echo "sudoers-Regel fehlerhaft – entfernt"; exit 1; }

for u in $UNITS; do
  install -m 644 "$DIR/$u.service" /etc/systemd/system/
done
systemctl daemon-reload
systemctl enable $UNITS
systemctl restart $UNITS
sleep 15
systemctl --no-pager --lines=0 status $UNITS slamwared | grep -E '●|Active:'
