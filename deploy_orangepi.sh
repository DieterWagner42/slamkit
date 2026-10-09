#!/bin/bash
# Programme auf den Orange Pi übertragen und den Mähplaner neu starten.
# Die Projekte auf dem Orange Pi (pathplanner/projects/) werden NICHT überschrieben –
# dort ist der Mähplaner jetzt zu Hause.
#   ./deploy_orangepi.sh [orangepi5pro|orangepi]   (SSH-Alias aus ~/.ssh/config)
set -e
cd "$(dirname "$0")"
HOST=${1:-orangepi5pro}   # Orange Pi 5 Pro (alter Orange Pi 5: orangepi)
tar --exclude='__pycache__' --exclude='pathplanner/projects' -czf - pathplanner pi \
  | ssh -o BatchMode=yes "$HOST" 'mkdir -p ~/slamkit && tar -xzf - -C ~/slamkit'
ssh -o BatchMode=yes "$HOST" 'set -e
  cd ~/slamkit && find pi pathplanner -name "*.py" -o -name "*.launch" -o -name "*.sh" -o -name "*.service" | xargs sed -i "s/\r$//"
  cp pi/mower_proto.py pi/mower_base_node.py pi/teleop_node.py pi/fake_teensy.py pi/lidar_sleep_node.py pi/obstacle.py pi/obstacle_node.py ~/mower_ws/src/mower/scripts/
  cp pi/mower_base.launch ~/mower_ws/src/mower/launch/
  chmod +x ~/mower_ws/src/mower/scripts/*.py pi/*.sh
  if systemctl is-enabled -q mower-planner 2>/dev/null; then
    # Autostart per systemd (pi/install_autostart.sh): Prozess beenden, systemd startet ihn neu.
    # mower.service (ROS-Knoten) wird NICHT angefasst: dafür "sudo systemctl restart mower".
    pkill -f "[s]erver.py 8080" || true; sleep 4
  else
    pkill -f "[s]erver.py 8080" || true
    setsid nohup ~/slamkit/start_planner.sh >/dev/null 2>&1 < /dev/null &
    sleep 2
  fi
  curl -s -o /dev/null -w "Mähplaner: HTTP %{http_code}\n" http://127.0.0.1:8080/'
