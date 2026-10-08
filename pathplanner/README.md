# Mähplaner

PC-/Web-Programm zur Pfadplanung für den Mähroboter (Teensy 4.1 + Slamware-Lokalisierung).

```
pip install shapely
python server.py              → http://127.0.0.1:8080
python fake_robot.py          → Test-Gegenstelle auf 127.0.0.1:4500 (bis die Teensy-Seite existiert)
```

## Ablauf

1. **Rand aufzeichnen** – der Roboter wird manuell an der Außenkante einer Fläche entlanggefahren;
   die Spur seines Mittelpunkts ist der Rand (`boundary`). Sperrzonen (Beete, Bäume) genauso
   (`holes`). Zum Testen können Flächen, Sperrzonen und Wege auch mit der Maus gezeichnet werden.
2. **Bereiche übertragen** – „Roboter → Bereiche holen“ (`getrecordings`), danach in der
   Oberfläche nachbearbeiten (Werkzeug „Bearbeiten“): Eckpunkt jedes Elements direkt ziehen (Zeiger ✥),
   ◇ des ausgewählten Elements ziehen = Punkt einfügen (Zeiger +), Rechtsklick auf Eckpunkt = löschen,
   „Vereinfachen“ dünnt dichte Aufzeichnungen aus.
3. **Planen** – „Pfade planen“ (Strg+Enter).
4. **Plan übertragen** – „Roboter → Plan senden“.

Koordinaten: **Ladestation = Ursprung (0, 0)**, Achsen parallel zur Slamware-Karte, Meter,
Winkel CCW. `dock.yaw` = Ausfahrrichtung (rad); der Plan beginnt in dieser Richtung.
Station verschieben (orange Station ziehen – in „Ansehen“ oder „Bearbeiten“) verschiebt alle Flächen, Wege und
Hindernisse entgegengesetzt und führt `dock_in_map` nach; Pfeilspitze ziehen = Richtung (5°-Raster,
Umschalt = frei), alternativ Feld „Ausfahrrichtung“.
Flächen werden in der Listenreihenfolge gemäht (▲/▼).

**Außerhalb der Flächen fährt der Roboter nur auf Verbindungswegen.** Jeder Plan wird darauf
geprüft (`check_routes`): Fahrten außerhalb von Flächen und Wegen (ausgenommen die kurzen
Anschlüsse ≤ `attach_tol` an Station/Wege-Enden) ergeben eine FEHLER-Meldung und werden rot
gestrichelt markiert. Punkte genau auf dem Rand werden für die Wegsuche einige cm nach innen gezogen. Ein Weg gehört zu einer
Fläche bzw. zur Station, wenn sein Ende höchstens `attach_tol` (1 m) entfernt liegt; beim Zeichnen
und Ziehen rasten Enden am Flächenrand/an der Station ein, auf der Karte zeigt ein grünes Ende
„angebunden“, ein rotes „hängt in der Luft“. Ist eine Fläche über keinen Weg erreichbar, wird sie
nicht gemäht (rote FEHLER-Meldung) – es gibt keine geraden Notlinien quer durch Haus oder Beete.
Liegt die Station an/in einer Fläche (≤ 1 m), fährt der Roboter direkt hinein.

**Schmale Streifen** werden immer der Länge nach gemäht, egal welcher Bahnwinkel eingestellt ist:
- automatisch: Abschnitte einer Fläche, die schmaler als „Streifen bis“ (Standard 2 m) und
  mindestens doppelt so lang wie breit sind, bekommen Bahnen entlang ihrer eigenen Längsachse;
- manuell: Fläche mit dem Werkzeug **„✂ Teilen“** zerlegen (Schnittlinie quer durch die Fläche,
  Anfang und Ende außerhalb) und den Teil mit „Nur längs mähen (Streifen)“ markieren – dann
  ohne Randrunde, Bahnen bis an den Rand, an den Enden notfalls Drehen auf der Stelle.
  Die Richtung ist fest einstellbar (Bahnwinkel), leer = Längsachse des Teils.
- automatisch auch ganze Flächen, die schmaler als „Streifen bis“ und langgezogen sind
  (z. B. ein abgetrenntes Stück): immer längs, Bahnwinkel wird ignoriert.
Aneinandergrenzende Flächen (z. B. nach dem Teilen) sind direkt miteinander verbunden. Beim
Teilen werden die Teile in Fahrreihenfolge einsortiert; „Reihenfolge optimieren“ bestimmt die
kürzeste Abfolge ab der Station über Wege und angrenzende Flächen.

Bahnwinkel je Fläche: in der Auswahl eintragen (leer = automatisch); ein vorhandener Plan wird
bei Änderungen von Winkel oder Einstellungen automatisch neu gerechnet.

Projekte liegen als JSON unter `projects/` (Speichern/Laden, Strg+S); Export/Import als Datei.
Ungespeicherte Änderungen legt der Browser laufend als Entwurf ab; nach Neuladen oder Absturz
werden sie wiederhergestellt (bis gespeichert wird).

Überlappung benachbarter Bahnen in **Prozent der Schnittbreite** (0–90 %, Standard 15 %);
Bahnabstand = Schnittbreite × (1 − Überlappung). Alte Projekte mit Meterangabe werden umgerechnet.

## Slamkit-Anbindung (`slamkit.py`)

Der Server fragt das Slamkit (Slamware-RPC, Standard `127.0.0.1:1445`, am PC
`SLAMKIT_HOST=192.168.178.182`) 5× pro Sekunde nach Position und Lokalisierungs-Qualität – nur
lesend. Oben in der Werkzeugleiste: „Slamkit an · Lokalisierung n %“ (orange unter 50 %) bzw.
„Slamkit aus“. Ist es an, erscheint der Roboter als blauer Pfeil auf der Karte.

Umrechnung: Slamware-Kartenkoordinaten minus `dock_in_map` = Planer-Koordinaten (Station =
Ursprung, Achsen parallel). „Station = Roboterposition“ (Roboter steht in der Station) misst die
Station ein. Ohne Einmessung wird die rohe Kartenposition blass mit Hinweis gezeigt.

## Planung (`planner.py`)

| Schritt | Verfahren |
|---|---|
| Rand bereinigen | Douglas-Peucker (`smooth_tol`), Selbstüberschneidungen auflösen, Lücke Anfang/Ende schließen |
| Randpfad | standardmäßig **eine** Runde entlang der aufgezeichneten Randspur (Einstellung „Randrunden“), auch um Sperrzonen |
| Bahnen | parallele Bahnen im Innenbereich; Winkel automatisch = wenigste Bahnstücke (= wenigste Wenden) oder je Fläche fest |
| Reihenfolge | Mäander; bei nicht-konvexen Flächen/Sperrzonen Sprung zur nächsten offenen Bahn |
| Wenden | Dubins-Kurve mit `turn_radius`; passt sie nicht in die Fläche (bei nur einem Randpfad der Normalfall), enge Wende mit halbem Bahnabstand als Radius (Halbkreis – das kurveninnere Rad steht dabei fast bzw. dreht leicht rückwärts); sonst auf der Stelle drehen |
| Knicke | bis `fillet_max_deg` mit Bogen abgerundet, schärfere Ecken: anhalten und drehen |
| Leerfahrten | Sichtbarkeitsgraph innerhalb der Fläche; Meter über **ungemähtem** Gras kosten `unmowed_penalty`-fach → Wege laufen bevorzugt über Gemähtes |
| Nachmähen | ungemähte Reste (Keile an schrägen Rändern) bekommen eine Zusatzspur entlang ihrer Längsachse |

Ausgabe: Segmentliste aus Linien `L`, Bögen `A` (Mittelpunkt, Radius, Startwinkel, Überstreichwinkel)
und Drehungen `P`, jeweils mit Art (`lane`, `headland`, `turn`, `fill`, `transfer`, `transit`) und
Mähflag. Bögen statt Punktwolken: kompakt und der Roboter kennt die Soll-Krümmung (Vorsteuerung).

## Zeitplan, Richtungswechsel, optionale Flächen

Jede Fläche ist entweder **regelmäßig** oder **optional** („Mähen“ in der Flächenauswahl).
Der Planer rechnet bis zu vier Pläne:

| Plan | Flächen | Bahnwinkel |
|---|---|---|
| A | regelmäßige | wie eingestellt bzw. automatisch |
| B | regelmäßige | alle um 90° gedreht |
| MA | optionale (eigene Fahrt ab Station) | wie eingestellt |
| MB | optionale | um 90° gedreht |

Streifen (markiert, abgetrennt oder automatisch erkannt) bleiben in allen Plänen längs.
Optionale Flächen dürfen in A/B durchfahren, aber nicht gemäht werden.

Zeitplan (Abschnitt „Zeitplan“, wird mit den Plänen übertragen und vom Roboter ausgeführt),
je Plangruppe einstellbar:

| Plangruppe | Mähen alle | Uhrzeit | Richtung wechseln alle |
|---|---|---|---|
| regelmäßig (A/B) | `mow_every_days` (3) | `mow_time` (10:00) | `turn_every_days` (7) |
| optional (MA/MB) | `optional_every_days` (30) | `optional_time` (14:00) | `optional_turn_every_days` (30) |

Gleicher Wert bei „Mähen“ und „Richtung“ = Wechsel bei jedem Lauf. Uhrzeit = Ortszeit des
Roboters; läuft zur Startzeit noch ein Plan, startet der nächste direkt im Anschluss.

## Akku leer: Rückweg zur Station (`returns.py`, läuft später auf dem Roboter)

Der Roboter muss jederzeit zur Station zurückkönnen – nur innerhalb der Flächen oder auf den
Verbindungswegen. Der PC überträgt dafür mit den Plänen ein **Rückweg-Netz**: Knoten
(Sichtbarkeitsgraph je Fläche, Wegpunkte, Übergabepunkte, Station) mit vorberechnetem Restweg zur
Station und Zeiger auf den nächsten Knoten. Auf dem Roboter:

1. Fläche bestimmen, in der er steht (Punkt-in-Polygon, 0,3 m Toleranz).
2. Unter den Knoten dieser Fläche, die er in gerader Linie innerhalb der Fläche erreicht
   (Strecke schneidet keine Randkante), den mit kleinstem Abstand + Restweg wählen.
   Steht er auf einem Verbindungsweg: zum günstigeren Nachbarpunkt des Wegs.
3. Den „nächster Knoten“-Zeigern bis zur Station folgen.
4. Nach dem Laden denselben Weg zurück und den Plan an der unterbrochenen Stelle fortsetzen.

Werkzeug **„↩ Rückweg“** (Taste R): Klick auf einen Punkt zeigt den Rückweg, wie ihn der Roboter
rechnet. Die Statistik nennt den **längsten Rückweg** je Plan (Stichproben entlang des Plans) –
damit lässt sich die Akku-Reserve festlegen.

## Blockierte Bahn (`sim.py`, läuft später auf dem Roboter)

Der Roboter kennt Hindernisse nicht vorab. Pro Bahn führt er offene Intervalle mit erlaubten
Einfahrseiten. Trifft er auf ein Hindernis: zurücksetzen, quer auf die nächste freie Bahn (bis 3
weiter) wechseln, dort weiter; der Rest der blockierten Bahn wird später **von der anderen Seite**
angefahren. Liegt ein Rest zwischen zwei Hindernissen, wird seine Mitte seitlich angefahren.
Nächster Schritt jeweils = billigster Kandidat, Fahrwege über Gemähtes bevorzugt.
In der Oberfläche: Werkzeug „Hindernis“, Klicks setzen Hindernisse, „Simulieren“.
Vereinfachung der Simulation: Leerfahrten weichen bekannten Hindernissen aus, die der echte
Roboter erst bemerken würde; Randrunden werden nicht simuliert.

## Pfadfolge auf dem Roboter (Recherche-Ergebnis, noch nicht umgesetzt)

- **Pure Pursuit** ist einfach und robust, schneidet aber Kurven und hängt stark von der
  Vorausschau ab ([Regulated Pure Pursuit, arXiv 2305.20026](https://arxiv.org/pdf/2305.20026)).
  Für Mähbahnen mit nur 5 cm Überlappung zu ungenau.
- **Empfehlung:** Krümmungs-Vorsteuerung + Rückführung von Quer- und Richtungsfehler zum
  nächstgelegenen Punkt des aktuellen Segments (Kanayama-/Stanley-Art). Die Soll-Krümmung ist
  bei Linie/Bogen exakt bekannt:
  `ω = v·κ_soll + k_θ·e_θ + k_y·v·e_y`, Räder `v_l = v − ω·b/2`, `v_r = v + ω·b/2`
  (b = Spurbreite), Tempo in Bögen und bei großem Querfehler senken. `P`-Segmente: auf der
  Stelle drehen mit Richtungsregelung.
- Vorbild für Ablauf und Aufbau: [OpenMower](https://github.com/ClemensElflein/OpenMower)
  (Rand per Fernsteuerung einlernen, erst Randrunden, dann Bahnen) und
  [Fields2Cover](https://github.com/Fields2Cover/Fields2Cover) (Vorgewende, Bahnen, Dubins-Wenden,
  Boustrophedon-Zerlegung).
- **Risiko Lokalisierung:** OpenMower nutzt RTK-GPS. Ein 2D-Lidar-SLAM findet auf freien
  Rasenflächen wenig Merkmale, und Hangneigung kippt die Scan-Ebene. Die erreichbare
  Positionsgenauigkeit im Garten bestimmt die nötige Überlappung – vorher messen.

## Protokoll PC ↔ Roboter (`robotlink.py`)

TCP (Vorschlag Port 4500), Rahmung wie Slamware: JSON + `\n\r\n\r\n`.
Anfrage `{"command", "args", "request_id"}`, Antwort `{"request_id", "result": {"code": 1, ...}}`;
`code != 1` = Fehler mit `msg`.

| Befehl | args | Antwort `result` |
|---|---|---|
| `getrecordings` | – | `dock_in_map {x,y,yaw}`, `areas [{id,name,boundary,holes}]`, `transits [{id,name,points}]` – Koordinaten = Kartenkoordinaten minus Stationsposition (keine Drehung) |
| `plan_begin` | `id, variant ("A"/"B"/"MA"/"MB"), segments, lanes` | – (je Variante eine komplette Übertragung) |
| `plan_chunk` | `index, segs` (≤ 40) | – |
| `plan_lanes` | `index, lanes` (≤ 40) | – |
| `plan_end` | `id, variant, crc` | Roboter prüft Anzahl + CRC32 über die JSON-Nutzdaten aller Chunks |
| `rg_begin` / `rg_area` / `rg_transit` / `rg_nodes` / `rg_end` | Rückweg-Netz: Ränder, Wege, Knoten `[x, y, fläche, nächster, restweg]`, CRC | – (nach dem Zeitplan) |
| `setschedule` | `mow_every_days, turn_every_days, optional_every_days, optional_turn_every_days, mow_time, optional_time ("HH:MM")` | – (nach den Plänen) |

Segment kompakt: `["L", art, flags, x0, y0, x1, y1, lane]`, `["A", art, flags, cx, cy, r, a0, da, lane]`,
`["P", art, flags, x, y, h0, h1, lane]`; `art` = Index in `KINDS`, `flags` Bit 0 = mähen.
Bahn kompakt: `[id, area, scan, angle, y, xa, xb, order, dir]` (gedrehtes System der Fläche).
