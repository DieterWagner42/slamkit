# Orange Pi: Fahrwerk-Brücke (ROS Noetic)

Aufteilung:

| Teensy 4.1 (`mower_base/`) | Orange Pi (`pi/`, Heimnetz 192.168.178.182) |
|---|---|
| AS5600 mit 2 kHz, Radregelung (Kennlinie + PI), Odometrie, INA3221, Lichtschranke, Watchdog, Akku-Warnstufen | `/odom` für die slamware_ros_bridge, Fahrbefehle, später Pfadverfolgung, Zeitplan, Rückweg |

Verbindung: Patchkabel Pi `eth0` ↔ Teensy, UDP (Protokoll in `mower_proto.py`).

## Mähplaner auf dem Orange Pi

Läuft unter http://192.168.178.182:8080 (Autostart per crontab `@reboot`, Skript
`~/slamkit/start_planner.sh`, Log `~/slamkit/planner.log`). Aktualisieren vom PC aus mit
`./deploy_orangepi.sh` – die Projekte auf dem Orange Pi bleiben dabei unangetastet.

## Netzwerk am Pi

`eth0` bekommt eine feste Adresse im eigenen Netz (der Pi bleibt per WLAN im Heimnetz).
**Orange Pi 5 Pro:** Der einzige Ethernet-Anschluss (`enP4p65s0`) hängt derzeit am Heimnetz.
Im Mäher geht er an den Teensy, das Heimnetz läuft dann nur über WLAN (192.168.178.181):

```bash
sudo nmcli con mod "Wired connection 1" connection.autoconnect no
sudo nmcli con add type ethernet ifname enP4p65s0 con-name teensy \n     ipv4.method manual ipv4.addresses 10.42.0.1/24 ipv6.method ignore connection.autoconnect yes
```

Alter Orange Pi 5 – NetworkManager verwaltet die Schnittstellen (einmalig, mit sudo):

```bash
sudo nmcli con add type ethernet ifname eth0 con-name teensy      ipv4.method manual ipv4.addresses 10.42.0.1/24 ipv6.method ignore connection.autoconnect yes
```

Alternativ netplan, z. B. `/etc/netplan/60-teensy.yaml`:

```yaml
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: false
      addresses: [10.42.0.1/24]
```

`sudo netplan apply`, prüfen mit `ping 10.42.0.2` (Teensy muss laufen).
Hinweis: Hängt das Heimnetz bisher an `eth0`, braucht der Pi einen zweiten Netzanschluss
(USB-Ethernet) oder der Teensy kommt an den Switch (dann IPs im Sketch anpassen).

## Installation als ROS-Paket

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
catkin_create_pkg mower rospy nav_msgs geometry_msgs sensor_msgs std_msgs
mkdir -p mower/scripts mower/launch
cp <repo>/pi/mower_proto.py <repo>/pi/mower_base_node.py mower/scripts/
cp <repo>/pi/mower_base.launch mower/launch/
chmod +x mower/scripts/mower_base_node.py
cd ~/catkin_ws && catkin_make && source devel/setup.bash
roslaunch mower mower_base.launch
```

## Prüfen

```bash
rostopic hz /odom                 # ~100 Hz
rostopic echo /mower/status       # Rate, Paketverluste, Akku, Encoderfehler, Flags
rostopic echo /mower/battery_low
# Testfahrt (Rad aufgebockt!): 0,1 m/s für 2 s
rostopic pub -r 20 /mower/cmd_vel geometry_msgs/Twist '{linear: {x: 0.1}}'   # Strg+C = Stopp
```

Ohne Hardware: `python3 fake_teensy.py 127.0.0.1` auf dem Pi starten und den Knoten mit
`_teensy_ip:=127.0.0.1` laufen lassen.

## Handsteuerung mit Sony-Controller (`teleop_node.py`)

PS3 (Sixaxis/DualShock 3), DualShock 4 oder DualSense, per USB-Kabel oder Bluetooth. Gelesen wird
evdev (`/dev/input/eventN`, Gerät per Name gefunden) – der Kernel des Orange Pi 5 Pro hat kein
`joydev`, also kein `/dev/input/js0`. Kein ROS-Paket `joy` nötig. Die Handsteuerung hat Vorrang vor
der Pfadverfolgung.

| Taste | Wirkung |
|---|---|
| **L1 halten** | Totmanntaste – nur dann fährt der Roboter, loslassen = Stopp |
| linker Stick ↕ | vor/zurück |
| rechter Stick ↔ | drehen (bis 1,2 rad/s) |
| Steuerkreuz ↑/↓ | Geschwindigkeitsstufe 0,15 / 0,3 / 0,5 m/s |
| Kreis | sofort Stopp |

**PS3-Controller am Orange Pi 5 Pro (eingebautes Bluetooth, ohne USB-Steckplatz):** Er kennt kein
Pairing, sondern speichert eine Master-Adresse. (1) Am PC mit SixaxisPairTool die Master-Adresse auf
die Bluetooth-Adresse des Pro setzen (`bluetoothctl show`, hier `9C:B8:B4:8D:EC:8F`). (2) PS-Taste
drücken – im Log `journalctl -u bluetooth` steht dann „Refusing connection from <MAC>“. (3)
`sudo ./ps3_register.sh <MAC>` (trägt ihn als vertrauenswürdig ein, setzt `ClassicBondedOnly=false`).
(4) PS-Taste erneut drücken.

Der alte Orange Pi 5 hat **kein Bluetooth** (der WLAN-Stick RTL8188CUS kann nur WLAN). Für Bluetooth
einen USB-Stick nachrüsten (problemlos: CSR8510-Chip), dann koppeln:
`bluetoothctl` → `scan on` → Controller in den Kopplungsmodus (DualShock 4: Share + PS halten,
DualSense: Create + PS halten, bis das Licht schnell blinkt) → `pair <MAC>`, `trust <MAC>`,
`connect <MAC>`. Danach verbindet er sich mit der PS-Taste von selbst.

Kontrolle: `rostopic echo /mower/teleop_status`, `rostopic echo /mower/status` (zeigt „Steuerung
Controller“, solange L1 gedrückt ist).

## Akku

5S LiPo/Li-Ion, 18,5 V nominal, 37 Wh. INA3221: Kanal 1 = Ladespannung/-strom, Kanal 3 = Akku
(in der Bibliothek Index 0 bzw. 2). Der Teensy meldet „schwach“ (10 s unter 17,0 V = 3,4 V/Zelle)
und „kritisch“ (5 s unter 16,0 V = 3,2 V/Zelle); beide bleiben stehen, bis die Spannung 0,8 V
höher liegt (Laden). „Lädt“ = Ladestrom über 0,1 A → `/mower/charging` (Andocken erkannt).
Schwellen in `mower_base.ino`. `/mower/battery_low` → Pfadverfolgung bricht ab und fährt über das
Rückweg-Netz (`pathplanner/returns.py`) zur Station; bei „kritisch“ sendet der Knoten nur noch
STOP.
