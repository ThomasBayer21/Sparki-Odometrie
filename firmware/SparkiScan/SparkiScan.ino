/*
 * SparkiScan — Firmware für SLAM mit Sparki über Bluetooth.
 *
 * Hardware:
 *   - BT-Modul (RN-42 / BlueSMiRF) steckt im BT-Slot und läuft auf Serial1.
 *     Default-Baud des RN-42 ist 115200 (BT_BAUD unten ggf. anpassen).
 *   - USB-Serial (Serial) bleibt frei für Debug-Ausgaben.
 *   - Ultraschall-Sensor auf dem Servo, Servo-Winkel in SparkiLib-Einheiten:
 *     0 = Mitte/vorne, SERVO_LEFT = -80, SERVO_RIGHT = +80
 *     (roher Servo-Wert 0..180 entspricht Winkel = roh - 90).
 *
 * Protokoll (binär, Frames mit CRC8): siehe docs/protocol.md
 * Der ATmega macht bewusst nur das Nötigste: Motor-Schritte ausführen,
 * Servo-Sweep mit Median-Filter, Rohdaten als Frames rausschicken.
 * Odometrie, ICP, Grid, Visualisierung laufen auf dem Host (host/).
 */
#include <Sparki.h>

#define BT_BAUD      9600   // ArcBotics BT-Modul (HC-Serial) default: 9600 — siehe README
#define SYNC_BYTE    0xA5
#define MAX_ANGLES   64                       // max. Scan-Winkel pro Sweep
#define RX_MAX       16                       // größtes CMD-Payload (MOVE = 9 Bytes)
#define WATCHDOG_MS  3000     // ohne Befehl stoppen die Motoren
#define SERVO_SETTLE_MS 20    // Einschwingzeit des Servos pro Winkel
#define PING_GAP_MS  12       // Pause zwischen zwei Ultraschall-Messungen

// Befehlstypen Host -> Sparki
#define CMD_PING      0x01
#define CMD_MOVE      0x02
#define CMD_SCAN      0x03
#define CMD_STOP      0x04
#define CMD_SET_SPEED 0x05
#define CMD_SET_BAUD  0x06
// Antworten Sparki -> Host
#define RPL_PONG      0x81
#define RPL_MOVE_DONE 0x82
#define RPL_SCAN      0x83
#define RPL_LOG       0x84
#define RPL_ERR       0x85
#define RPL_ACK       0x86

uint8_t motorSpeed = 45;          // 0..100 — lieber langsam, das macht die Odometrie genauer
unsigned long lastCmdMs = 0;

// RAM des ATmega32U4 ist knapp (2,5 kB): ein gemeinsamer TX-Puffer, RX-Puffer klein.
static uint8_t txBuf[3 + 2 * MAX_ANGLES];  // Body = TYPE, SEQ, LEN, PAYLOAD
uint8_t rxBuf[3 + RX_MAX];

uint8_t crc8Update(uint8_t crc, uint8_t b) {
  crc ^= b;
  for (uint8_t i = 0; i < 8; i++)
    crc = (crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1);
  return crc;
}

uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) crc = crc8Update(crc, data[i]);
  return crc;
}

// Antworten gehen an den Port, von dem der Befehl kam (Serial1 = BT, Serial = USB).
// Damit lässt sich die Kette auch ohne BT-Modul komplett über USB testen.
Stream *replyPort = &Serial1;

// txBuf muss bereits BODY (TYPE, SEQ, LEN, PAYLOAD) enthalten, len = Payload-Länge
void flushFrame(uint8_t len) {
  replyPort->write(SYNC_BYTE);
  replyPort->write(txBuf, 3 + len);
  replyPort->write(crc8(txBuf, 3 + len));
}

void sendFrame(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len) {
  txBuf[0] = type;
  txBuf[1] = seq;
  txBuf[2] = len;
  for (uint8_t i = 0; i < len; i++) txBuf[3 + i] = payload[i];
  flushFrame(len);
}

void sendLog(uint8_t seq, const char *msg) {
  uint8_t len = strlen(msg);
  if (len > 180) len = 180;
  // Log geht an beide Ports (Debug über USB + BT)
  Stream *save = replyPort;
  replyPort = &Serial1; sendFrame(RPL_LOG, seq, (const uint8_t *)msg, len);
  replyPort = &Serial;  sendFrame(RPL_LOG, seq, (const uint8_t *)msg, len);
  replyPort = save;
}

// --- Befehle ---

// Beide Räder um leftSteps/rightSteps Schritte bewegen (negativ = rückwärts),
// blockiert bis fertig, meldet die tatsächlich kommandierten Schritte zurück.
void cmdMove(int32_t leftSteps, int32_t rightSteps, uint8_t speed, uint8_t seq) {
  if (speed == 0) speed = motorSpeed;
  if (speed > 100) speed = 100;
  int ldir = (leftSteps >= 0) ? DIR_CCW : DIR_CW;   // vorwärts: LEFT=CCW, RIGHT=CW
  int rdir = (rightSteps >= 0) ? DIR_CW : DIR_CCW;
  unsigned long lsteps = (leftSteps >= 0) ? (unsigned long)leftSteps : (unsigned long)(-leftSteps);
  unsigned long rsteps = (rightSteps >= 0) ? (unsigned long)rightSteps : (unsigned long)(-rightSteps);
  sparki.motorRotate(MOTOR_LEFT, ldir, speed, lsteps);
  sparki.motorRotate(MOTOR_RIGHT, rdir, speed, rsteps);
  while (sparki.areMotorsRunning()) { delay(1); }
  uint8_t p[8];
  memcpy(p, &leftSteps, 4);
  memcpy(p + 4, &rightSteps, 4);
  sendFrame(RPL_MOVE_DONE, seq, p, 8);
}

// Servo von aMin bis aMax in step-Schritten sweepen, pro Winkel `samples` Messungen
// (Median gegen Ausreißer), Ergebnis als RPL_SCAN senden. Winkel sind int8 (0 = vorne).
void cmdScan(int8_t aMin, int8_t aMax, uint8_t step, uint8_t samples, uint8_t seq) {
  if (samples < 1) samples = 1;
  if (samples > 8) samples = 8;
  uint8_t count = 0;
  txBuf[0] = RPL_SCAN;
  txBuf[1] = seq;
  txBuf[2] = 0;  // LEN-Platzhalter
  txBuf[3] = (uint8_t)aMin;
  txBuf[4] = step;
  txBuf[5] = 0;  // count-Platzhalter
  for (int16_t a = aMin; a <= aMax && count < MAX_ANGLES; a += step) {
    sparki.servo(a);
    delay(SERVO_SETTLE_MS);
    uint16_t vals[8];
    for (uint8_t i = 0; i < samples; i++) {
      // ping_single(): eine Messung — ping() macht schon 5 + Median, wir mitteln selbst
      int cm = sparki.ping_single();  // cm, <= 0 oder > 400 -> kein Echo
      vals[i] = (cm <= 0 || cm > 400) ? 0xFFFF : (uint16_t)(cm * 10);  // mm
      delay(PING_GAP_MS);
    }
    for (uint8_t i = 1; i < samples; i++) {  // Insertion-Sort, danach Median
      uint16_t v = vals[i];
      int8_t j = i - 1;
      while (j >= 0 && vals[j] > v) { vals[j + 1] = vals[j]; j--; }
      vals[j + 1] = v;
    }
    uint16_t med = vals[samples / 2];
    txBuf[6 + 2 * count] = med & 0xFF;
    txBuf[6 + 2 * count + 1] = (med >> 8) & 0xFF;
    count++;
  }
  txBuf[5] = count;
  txBuf[2] = 3 + 2 * count;
  flushFrame(3 + 2 * count);
}

void dispatch(uint8_t type, uint8_t seq, const uint8_t *p, uint8_t len) {
  switch (type) {
    case CMD_PING: {
      uint32_t ms = millis();
      sendFrame(RPL_PONG, seq, (const uint8_t *)&ms, 4);
      break;
    }
    case CMD_MOVE: {
      if (len < 9) { sendFrame(RPL_ERR, seq, &type, 1); return; }
      int32_t l, r;
      memcpy(&l, p, 4);
      memcpy(&r, p + 4, 4);
      cmdMove(l, r, p[8], seq);
      break;
    }
    case CMD_SCAN: {
      if (len < 4) { sendFrame(RPL_ERR, seq, &type, 1); return; }
      cmdScan((int8_t)p[0], (int8_t)p[1], p[2], p[3], seq);
      break;
    }
    case CMD_STOP:
      sparki.moveStop();
      sendLog(seq, "stop");
      break;
    case CMD_SET_SPEED:
      if (len >= 1) motorSpeed = p[0] > 100 ? 100 : p[0];
      sendLog(seq, "speed ok");
      break;
    case CMD_SET_BAUD: {
      if (len < 4) { sendFrame(RPL_ERR, seq, &type, 1); return; }
      uint32_t baud;
      memcpy(&baud, p, 4);
      Serial1.end();
      Serial1.begin(baud);
      sendFrame(RPL_ACK, seq, 0, 0);
      break;
    }
    default:
      sendFrame(RPL_ERR, seq, &type, 1);
      break;
  }
}

// --- Frame-Decoder (State Machine, resynchronisiert über SYNC + CRC) ---
enum RxState { S_SYNC, S_TYPE, S_SEQ, S_LEN, S_PAYLOAD, S_CRC };
uint8_t st = S_SYNC, rxType = 0, rxSeq = 0, rxLen = 0, rxIdx = 0, rxCrc = 0;
Stream *rxSrc = &Serial1;  // Port, von dem zuletzt gelesen wurde

void handleByte(uint8_t b) {
  switch (st) {
    case S_SYNC:
      if (b == SYNC_BYTE) { rxCrc = 0; rxLen = 0; st = S_TYPE; }
      break;
    case S_TYPE: rxType = b; rxBuf[0] = b; rxCrc = crc8Update(rxCrc, b); st = S_SEQ; break;
    case S_SEQ:  rxSeq = b; rxBuf[1] = b; rxCrc = crc8Update(rxCrc, b); st = S_LEN; break;
    case S_LEN:
      rxLen = b; rxBuf[2] = b; rxCrc = crc8Update(rxCrc, b); rxIdx = 0;
      if (rxLen > RX_MAX) { st = S_SYNC; return; }  // LEN zu groß -> verwerfen
      st = rxLen ? S_PAYLOAD : S_CRC;
      break;
    case S_PAYLOAD:
      rxBuf[3 + rxIdx] = b; rxCrc = crc8Update(rxCrc, b); rxIdx++;
      if (rxIdx >= rxLen) st = S_CRC;
      break;
    case S_CRC:
      st = S_SYNC;
      if (b != rxCrc) { sendLog(rxSeq, "CRC-Fehler, Frame verworfen"); return; }
      replyPort = rxSrc;  // Antwort geht an den Port, von dem der Befehl kam
      dispatch(rxType, rxSeq, rxBuf + 3, rxLen);
      lastCmdMs = millis();
      break;
  }
}

void setup() {
  sparki.begin();
  sparki.servo(SERVO_CENTER);
  Serial.begin(115200);    // Debug über USB
  Serial1.begin(BT_BAUD);  // Bluetooth-Modul
  delay(500);
  sendLog(0, "SparkiScan bereit");
  Serial.print("SparkiScan bereit — BT auf Serial1, ");
  Serial.print(BT_BAUD);
  Serial.println(" baud");
}

void loop() {
  // Befehle von beiden Ports: Serial1 = Bluetooth-Modul, Serial = USB (Fallback/Test)
  while (Serial1.available()) { rxSrc = &Serial1; handleByte((uint8_t)Serial1.read()); }
  while (Serial.available())  { rxSrc = &Serial;  handleByte((uint8_t)Serial.read()); }
  if (lastCmdMs && millis() - lastCmdMs > WATCHDOG_MS) {  // Sicherheit: Motor-Stopp
    sparki.moveStop();
    lastCmdMs = 0;
  }
}
