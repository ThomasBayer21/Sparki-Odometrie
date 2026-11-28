# Bluetooth-Protokoll Sparki ↔ Host

Binär, little-endian, robust gegen Bitfehler (CRC8) und Byte-Loss (Resync über SYNC).
Transport: `Serial1` auf dem ATmega (BT-Modul RN-42/BlueSMiRF, default 115200 baud) ↔
Host-seitig `/dev/rfcomm0` (pyserial) oder direkter RFCOMM-Socket (`--bt MAC`).

## Frame-Layout

| Offset | Feld | Inhalt |
|---|---|---|
| 0 | SYNC | `0xA5` |
| 1 | TYPE | Befehl/Antwort (siehe unten) |
| 2 | SEQ | Sequenznummer, Antwort echoed die Anfrage |
| 3 | LEN | Payload-Länge 0..255 |
| 4..4+LEN-1 | PAYLOAD | |
| 4+LEN | CRC8 | Poly `0x07`, Init `0x00` über TYPE, SEQ, LEN, PAYLOAD |

## Host → Sparki

| TYPE | Name | Payload | Antwort |
|---|---|---|---|
| `0x01` | CMD_PING | — | RPL_PONG |
| `0x02` | CMD_MOVE | `int32 left_steps`, `int32 right_steps` (negativ = rückwärts), `uint8 speed_pct` | RPL_MOVE_DONE (blockiert bis die Motoren fertig sind) |
| `0x03` | CMD_SCAN | `int8 a_min`, `int8 a_max`, `uint8 step_deg`, `uint8 samples` | RPL_SCAN (blockiert bis der Sweep fertig ist) |
| `0x04` | CMD_STOP | — | RPL_LOG "stop" |
| `0x05` | CMD_SET_SPEED | `uint8 speed_pct` (0..100) | RPL_LOG |

Servo-Winkel sind int8 in SparkiLib-Einheiten: **0 = geradeaus**, -80..+80 (roher
Servo-Wert 0..180 entspricht `roh - 90`). `samples` = Anzahl Ultraschall-Messungen
pro Winkel; die Firmware bildet daraus den **Median** (Ausreißer von spiegelnden
Flächen werden so unterdrückt).

## Sparki → Host

| TYPE | Name | Payload |
|---|---|---|
| `0x81` | RPL_PONG | `uint32 uptime_ms` |
| `0x82` | RPL_MOVE_DONE | `int32 left_steps`, `int32 right_steps` (tatsächlich kommandiert — open loop, Schrittmotoren) |
| `0x83` | RPL_SCAN | `int8 a_min`, `uint8 step`, `uint8 count`, dann `count × uint16 range_mm`; Winkel = `a_min + i*step`; `0xFFFF` = kein Echo |
| `0x84` | RPL_LOG | UTF-8 Debug-Text |
| `0x85` | RPL_ERR | `uint8 code` |

## Hinweise

- Der Host antwortet auf Timeouts mit einem Retry (gleicher Befehl, neue SEQ).
- Auf dem ATmega läuft ein Watchdog: 3 s nach dem letzten gültigen Frame → `moveStop()`.
- Ein einzelnes CMD_MOVE ist auf `int32` Schritte begrenzt — praktisch mehrere Meter,
  also deutlich mehr als je nötig.
- Maximaler sinnvoller Messwert: 4000 mm (4 m); `0xFFFF` = kein Echo.
