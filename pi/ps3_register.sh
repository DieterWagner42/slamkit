#!/bin/bash
# PS3-Controller (Sixaxis/DualShock 3) per Bluetooth am Orange Pi anmelden, OHNE ihn hier per USB
# anzustecken. Vorher am PC mit SixaxisPairTool die Master-Adresse auf die Bluetooth-Adresse
# dieses Rechners setzen (bluetoothctl show → "Controller ...").
#
#   sudo ./ps3_register.sh <MAC des Controllers>
#
# Legt den Controller als bekanntes, vertrautes Gerät in BlueZ an und erlaubt nicht gebundene
# HID-Geräte (ClassicBondedOnly=false) – der PS3-Controller kennt kein richtiges Pairing.
set -e
MAC=$(echo "$1" | tr a-f A-F)
if ! [[ "$MAC" =~ ^([0-9A-F]{2}:){5}[0-9A-F]{2}$ ]]; then
  echo "Aufruf: sudo $0 AA:BB:CC:DD:EE:FF  (MAC des Controllers)"; exit 1
fi
[ "$(id -u)" = 0 ] || { echo "Bitte mit sudo starten"; exit 1; }
ADAPTER=$(ls /var/lib/bluetooth | grep -E '^([0-9A-F]{2}:){5}[0-9A-F]{2}$' | head -1)
[ -n "$ADAPTER" ] || { echo "Kein Bluetooth-Adapter unter /var/lib/bluetooth"; exit 1; }
echo "Adapter $ADAPTER  →  Controller $MAC"

CONF=/etc/bluetooth/input.conf
if grep -qE '^ClassicBondedOnly=false' $CONF; then
  echo "$CONF: ClassicBondedOnly=false schon gesetzt"
else
  cp -n $CONF $CONF.orig
  sed -i -E 's/^#?ClassicBondedOnly=.*/ClassicBondedOnly=false/' $CONF
  grep -q '^ClassicBondedOnly=false' $CONF || sed -i '/^\[General\]/a ClassicBondedOnly=false' $CONF
  echo "$CONF: ClassicBondedOnly=false gesetzt (Original: $CONF.orig)"
fi

D=/var/lib/bluetooth/$ADAPTER/$MAC
mkdir -p "$D"
cat > "$D/info" <<EOF
[General]
Name=PLAYSTATION(R)3 Controller
Class=0x000508
SupportedTechnologies=BR/EDR;
Trusted=true
Blocked=false
Services=00001124-0000-1000-8000-00805f9b34fb;

[DeviceID]
Source=2
Vendor=1356
Product=616
Version=0
EOF
chmod 700 "$D"; chmod 600 "$D/info"

# HID-Dienstbeschreibung (SDP) vorgeben: BlueZ 5.53 bekommt sie am Pro vom Controller nicht
# ("error updating services: Input/output error") und legt dann kein Eingabegerät an. Darin der
# echte DualShock-3-Report-Deskriptor (148 Byte, Eingabe-Report 1 = 48 Byte); hid-sony ersetzt ihn
# bei Bluetooth NICHT. Steuerkanal PSM 0x11, Datenkanal PSM 0x13.
C=/var/lib/bluetooth/$ADAPTER/cache
mkdir -p "$C"
CF="$C/$MAC"
[ -f "$CF" ] && cp "$CF" "$CF.orig"
cat > "$CF" <<EOF
[General]
Name=PLAYSTATION(R)3 Controller

[ServiceRecords]
0x00010000=3601910900000A000100000900013503191124090004350D350619010009001135031900110900053503191002090006350909656E09006A0901000900093508350619112409010009000D350F350D350619010009001335031900110901002513576972656C65737320436F6E74726F6C6C6572090101250F47616D6520436F6E74726F6C6C6572090102251B536F6E7920436F6D707574657220456E7465727461696E6D656E740902000901000902010901110902020808090203080009020428000902052801090206359A35980822259405010904A101A102850175089501150026FF00810375019513150025013500450105091901291381027501950D0600FF8103150026FF0005010901A10075089504350046FF0009300931093209358102C00501951309018102950C81017510950426FF0346FF0309018102C0A1028502750895300901B102C0A10285EE750895300901B102C0A10285EF750895300901B102C0C009020735083506090409090100090209280109020A280109020B09010009020C091F4009020D280009020E2800
EOF
chmod 600 "$CF"
modprobe hidp || true
modprobe hid_sony || true
systemctl restart bluetooth
sleep 2
echo "Fertig. Jetzt die PS-Taste am Controller drücken."
