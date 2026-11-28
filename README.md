# Sparki-Odometrie — SLAM mit Ultraschall-Servo-Scan + Schrittmotor-Odometrie über Bluetooth

Sparki hat kein Lidar, aber zwei **Schrittmotoren**: Die Pose (x, y, θ) lässt sich
direkt aus den Schrittimpulsen integrieren (Differential-Drive-Modell) — ohne Encoder.
Ein Ultraschall-Sensor auf einem Servo tastet die Umgebung als rotierender Scanner ab.
Die rechenintensive Pipeline (ICP, Occupancy Grid, Loop Closure, Visualisierung) läuft
auf dem Laptop, der Sparki nur Rohdaten über das **Bluetooth-Modul** schickt.

```
┌──────────────┐   Bluetooth (Serial1, 115200 baud)   ┌──────────────────────┐
│  SparkiScan  │  ◄──────── binäre Frames + CRC8 ────► │  Host (Python)       │
│  (ATmega)    │                                       │  Odometrie → ICP     │
│  - Motoren   │   MOVE: Schritte ──► MOVE_DONE       │  → Occupancy Grid    │
│  - Servo-Scan│   SCAN: Winkel ────► RPL_SCAN (mm)   │  → Loop Closure      │
│  - Watchdog  │                                       │  → Live-Karte (mpl)  │
└──────────────┘                                       └──────────────────────┘
```

## Aufbau

```
├── firmware/SparkiScan/SparkiScan.ino   # Arduino-Sketch für den Sparki (SparkiLib)
├── host/
│   ├── sparkimap/                       # Python-Paket
│   │   ├── protocol.py                  # Frame-Format + CRC8 (docs/protocol.md)
│   │   ├── link.py                      # Transport: /dev/rfcomm0, BT-Socket (--bt MAC), Sim
│   │   ├── odometry.py                  # Pose-Integration aus Schritten + Calibration
│   │   ├── scan.py / grid.py            # Scan-Punkte / Occupancy Grid (Log-Odds, 5-cm-Zellen)
│   │   ├── icp.py                       # Point-to-Point-ICP (2D, SVD)
│   │   ├── slam.py                      # Pipeline + Loop Closure (Residuen-Verteilung)
│   │   ├── viz.py                       # Matplotlib-Live-Karte
│   │   └── sim.py                       # virtueller Sparki (Tests ohne Hardware)
│   ├── run_live.py                      # Live-Mapping (Demo-Fahrt, Teleop, Replay, --sim)
│   ├── calibrate.py                     # mm/Schritt + Spurweite ausmessen
│   └── tests/test_pipeline.py           # Tests inkl. End-to-End gegen den Simulator
├── docs/protocol.md                     # Frame-Protokoll
└── docs/map_sim.png                     # Beispiel-Karte aus dem Simulatorlauf
```

## Quickstart

### 1. Bluetooth koppeln (Linux, getestet mit dem ArcBotics-Modul)

Das ArcBotics-BT-Modul (HC-Serial, meldet sich als **„ArcBotics“**) hat:
**PIN `0000`** (getestet; die aufgedruckte/doc-PIN `217982` wird von diesem Modul
abgelehnt — ggf. wurde es umkonfiguriert) und **Default-Baud 9600**
(Firmware: `BT_BAUD 9600`).

```bash
bluetoothctl
[bluetoothctl] scan on            # -> Device 98:D3:31:F7:A1:58 ArcBotics (MAC notieren!)
[bluetoothctl] pair 98:D3:31:F7:A1:58     # PIN when prompted: 0000
[bluetoothctl] trust 98:D3:31:F7:A1:58
[bluetoothctl] quit
```

Host-seitig zwei Wege (direkter RFCOMM-Socket braucht kein rfcomm-Device):

```bash
python3 host/run_live.py --bt 98:D3:31:F7:A1:58          # direkter BT-Socket (Linux)
# oder klassisch: sudo rfcomm bind 0 98:D3:31:F7:A1:58  ->  /dev/rfcomm0
python3 host/run_live.py --port /dev/rfcomm0
```

Falls das Modul mal auf eine andere Baudrate konfiguriert wurde: über USB verbinden
(`--port /dev/ttyACM0`) und `link.set_baud(...)` — die Firmware kann Serial1 zur
Laufzeit umstellen (`CMD_SET_BAUD`). Zum Ausprobieren: `host/tests/` bzw. `calibrate.py --port ...`.

### 2. Firmware flashen

Voraussetzungen (getestet mit Arduino IDE v2 als Flatpak unter Linux):

```bash
# SparkiLib manuell installieren (aus dem ArcBotics-Repo, + library.properties):
mkdir -p ~/Arduino/libraries/SparkiLib
git clone --depth 1 https://github.com/ArcBotics/Sparki.git /tmp/sparki
cp -r "/tmp/sparki/Arduino Library/." ~/Arduino/libraries/SparkiLib/
rm -rf ~/Arduino/libraries/SparkiLib/examples
printf 'name=SparkiLib\nversion=1.0.0\nauthor=ArcBotics\nmaintainer=ArcBotics\nsentence=Sparki robot library.\nparagraph=Motors, servo, sensors, LCD.\ncategory=Device Control\nurl=https://github.com/ArcBotics/Sparki\narchitectures=avr\n' \
  > ~/Arduino/libraries/SparkiLib/library.properties

# Flatpak-IDE Zugriff auf USB-Serial geben:
flatpak override --user --device=all cc.arduino.IDE2
```

In der IDE: Sketch `firmware/SparkiScan/SparkiScan.ino` öffnen, Board
**„Arduino Leonardo“** (Sparki hat den ATmega32U4 — gleiches Board-Profil genügt),
Port z. B. `/dev/ttyACM0` wählen, Hochladen. BT-Modul steckt im BT-Slot (TX/RX/GND/VCC);
Debug-Ausgaben laufen parallel über USB (`Serial`), Befehle kommen über `Serial1`.

**Kontrollieren, ob der Sparki am USB erkannt wird** (Datakabel verwenden!):

```bash
watch -n 1 lsusb          # beim Einstecken muss ein Atmel/Arduino-Gerät erscheinen
ls /dev/ttyACM*           # -> /dev/ttyACM0
```

Firmware bauen/flashen ohne IDE (arduino-cli, Board-Profil `arduino:avr:leonardo`):

```bash
# Flashen (robust, kein Reset-Button nötig — 1200-Baud-Touch resettet ins Bootloader-Fenster):
bash scripts/flash.sh                 # default-Port /dev/ttyACM0, optional: bash scripts/flash.sh /dev/ttyACM1

# Port-Verhalten: nach Reset enumeriert der 32u4 ~8 s als /dev/ttyACM0 (Bootloader-Fenster,
# genau da flasht avrdude), danach startet der Sketch und der Port bleibt DAUERHAFT sichtbar.
ls /dev/ttyACM0
```

Die Firmware versteht Befehle auf **beiden** Ports: `Serial1` = Bluetooth-Modul, `Serial` = USB
(Antworten gehen jeweils an den Port, von dem der Befehl kam) — deshalb lässt sich die komplette
Kette auch ohne BT-Modul über USB testen:

```bash
python3 host/run_live.py --port /dev/ttyACM0 --teleop     # w/s/a/d fahren, Leertaste = Scan
python3 host/calibrate.py --port /dev/ttyACM0             # Kalibrierung über USB
```

### 3. Kalibrieren (wichtig!)

```bash
python3 host/calibrate.py --bt AA:BB:CC:DD:EE:FF
```

Misst `mm_per_step` (1 m geradeaus fahren, Ist-Strecke eintragen) und
`track_width_mm` (360° auf der Stelle, Ist-Winkel eintragen) und speichert
`host/calibration.json`. Ohne das driftet die Odometrie systematisch.

### 4. Karte aufnehmen

```bash
python3 host/run_live.py --bt AA:BB:CC:DD:EE:FF            # Demo: Rechteck abfahren + Live-Karte
python3 host/run_live.py --bt AA:BB:CC:DD:EE:FF --teleop   # selbst fahren: w/s/a/d, Leertaste = Scan, q = Ende
python3 host/run_live.py --bt ... --log fahrt.jsonl        # aufzeichnen
python3 host/run_live.py --replay fahrt.jsonl --headless --out karte.png   # offline neu rechnen
```

Ohne Hardware testen (virtueller Sparki im simulierten Raum):

```bash
python3 host/run_live.py --sim --headless --out docs/map_sim.png
python3 host/tests/test_pipeline.py
```

## Pipeline (hostseitig)

1. **Odometrie**: Jeder MOVE liefert linke/rechte Schrittzahl → `ds`, `dθ`
   (Differential-Drive), Pose per Midpoint-Integration. Kalibriert über `calibration.json`.
2. **Scan-Matching (ICP)**: Neuer Scan wird gegen die belegten Zellen der Karte
   gematcht (NN-Korrespondenzen, Outlier-Rejection, geschlossene 2D-Lösung per SVD).
   Nur **kleine** Korrekturen (< 10 cm / < 0.1 rad) werden akzeptiert — große Sprünge
   sind in symmetrischen Räumen fast immer falsche Matches.
3. **Occupancy Grid** (5 cm Zellen, Log-Odds nach Thrun): Strahl vom Roboter zum
   Messpunkt — freie Zellen runter, Endzelle hoch.
4. **Loop Closure**: Pose nahe an einer früheren Pose → ICP gegen die Karte; bei
   sehr guter Übereinstimmung (Fitness < 5 cm) werden die Residuen **linear auf alle
   Posen dazwischen verteilt** und die Karte neu aufgebaut.

## Stolpersteine (Erfahrungswerte)

- **Langsam fahren** (Speed ~30–45): die Odometrie-Genauigkeit steigt enorm.
- **Servo-Spiel** messen/korrigieren, sonst verdreht sich die Karte.
- **Breiter Messkegel (~15°)** verschmiert Ecken → Median über mehrere Messungen
  pro Winkel (macht die Firmware bereits) und mehrere Scans fusionieren.
- **Spiegelnde/schräge Flächen** erzeugen Ausreißer → Medianfilter + ICP-Outlier-Rejection.
- Symmetrische Räume (leerer quadratischer Raum) sind die Schwachstelle von
  Scan-Matching — darum werden große ICP-Sprünge verworfen und Loop Closure streng geprüft.
- Bluetooth ist ein Stream: Frames haben CRC8 + Sequenznummer, der Host macht Retries.

## Ausblick

Pose-Graph-Optimization statt Residuen-Verteilung, Live-Karte als WebSocket-Dashboard
oder Jupyter-Notebook (`host/notebooks/live_map.ipynb`), ESP32/Raspberry Pi am TTL-Port
für rechenintensive Teile onboard.
