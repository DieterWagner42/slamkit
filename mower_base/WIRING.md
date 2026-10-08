# Verdrahtung Teensy 4.1 (mower_base)

**Der Teensy 4.1 arbeitet mit 3,3 V und verträgt an keinem Pin 5 V.** Alle Signale, die am
Teensy ankommen (I2C, Lichtschranke, Not-Aus), dürfen höchstens 3,3 V haben.

| Funktion | Teensy-Pin | Gegenstelle | Hinweis |
|---|---|---|---|
| I2C `Wire` SDA / SCL | 18 / 19 | MCP4728 (0x60), INA3221 (0x40) | Pull-ups nach **3,3 V** |
| I2C `Wire1` SDA1 / SCL1 | 17 / 16 | AS5600 **links** (0x36) | eigener Bus (feste Adresse) |
| I2C `Wire2` SDA2 / SCL2 | 25 / 24 | AS5600 **rechts** (0x36) | eigener Bus |
| Richtung links | 2 | Motortreiber links DIR | LOW = vorwärts |
| Richtung rechts | 3 | Motortreiber rechts DIR | HIGH = vorwärts |
| Bremse (beide) | 4 | Motortreiber BREAK | HIGH = fahren, LOW = bremsen |
| Lichtschranke | 5 | Ausgang Lichtschranke | aktiv LOW, interner Pull-up; 5-V-Ausgang → Spannungsteiler |
| Not-Aus (optional) | frei wählbar, `ESTOP_PIN` | Taster nach GND | LOW = Not-Aus |
| Ethernet | 6-pol. Stiftleiste neben USB | PJRC Ethernet Kit (MagJack) | Patchkabel zum Orange Pi (eth0) |
| GND | GND | gemeinsame Masse aller Teile | |

DAC-Kanäle: **A = links, C = rechts** (wie im ESP32-Sketch). INA3221: **Kanal 1 = Ladung,
Kanal 3 = Akku**, Shunt 0,1 Ω angenommen.

## Wichtig

- **MCP4728 mit derselben Spannung versorgen wie am ESP32.** Die DAC-Ausgangsspannung reicht von
  0 bis zur Versorgung des MCP4728. Die Kennlinie `calcADC` wurde mit dem ESP32-Aufbau
  ermittelt und gilt nur bei gleicher Versorgung.
- **AS5600-DIR-Pin fest auf GND** (am ESP32 hing er an GPIO 4). Die Zählrichtung ist im
  Sketch einstellbar (`ENC_L_INVERT`, `ENC_R_INVERT`).
- **Versorgung:** Bekommt der Teensy 5 V über VIN und hängt gleichzeitig per USB am PC, die
  Brücke VUSB–VIN auf der Unterseite auftrennen (oder eine Diode setzen). Sonst speisen sich
  PC und Bordnetz gegenseitig.
- **I2C-Pull-ups** auf den Breakout-Platinen müssen nach 3,3 V gehen, nicht nach 5 V.

## Reihenfolge der Inbetriebnahme

1. `hw_check` (schaltet nichts): I2C-Geräte, Encoder (Rad von Hand drehen), INA3221, Ethernet-Link,
   Lichtschranke prüfen.
2. Motoren mit **aufgebockten Rädern** testen.
3. `mower_base` + Orange Pi (`eth0` = 10.42.0.1) über das Patchkabel.
