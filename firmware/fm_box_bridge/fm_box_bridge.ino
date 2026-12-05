// FM arm - control box Arduino Nano: USB <-> RS-485 bridge + E-stop / motor power supervisor.
// Protocol: release/docs/protocol.md (address B = this board, address A = the Mega in the arm base).
// Safety behaviour: release/docs/electrical-design.md section 7.
//
// Pins (Arduino Nano, ATmega328P, powered from the laptop USB only - its 5V pin is NOT tied to the box buck):
//   D8  AltSoftSerial RX  <- RS-485 module RXD/RO   (AltSoftSerial fixes RX = D8, TX = D9 on the 328P)
//   D9  AltSoftSerial TX  -> 1 kOhm -> RS-485 module TXD/DI
//   D4  RELAY_REQ  -> 330 Ohm -> E-stop NC contact -> ULN2003 IN1 (ULN OUT1 sinks the relay coil)
//   D5  NC_SENSE   <- the ULN IN1 node (HIGH only when D4 is HIGH and the NC contact is closed)
//   D6  NO_SENSE   <- E-stop NO contact, other side to GND (INPUT_PULLUP: LOW = button pressed)
//   D7  POWER LED  -> 220 Ohm -> green LED -> GND
//   A0  VMOT_SW sense through 100k / 10k divider (switched motor power, after the relay)
// The E-stop cuts the relay coil in hardware (NC contact in series with the drive). This firmware only
// adds: latch-off until the host sends RESET + POWER,ON, contact cross-checks, relay weld and motor
// power checks, and telling the Mega (ESTOP frame) and the host (STATUS / EVT lines).
#include <AltSoftSerial.h>
#include <FmProto.h>

#define FW_VERSION "fm-box-1.0.0"
#define PROTO_VERSION 1
#define USB_BAUD 115200UL
#define LINK_BAUD 38400UL
#define REPLY_TIMEOUT_MS 400UL     // Mega must answer a forwarded request within this
#define VMOT_DIV 11.0f             // (100k + 10k) / 10k
#define VMOT_UP_V 20.0f            // must be reached within VMOT_UP_MS of closing the relay
#define VMOT_UP_MS 300UL
#define VMOT_LOST_V 16.0f          // below this while on (for 50 ms) = supply lost
#define VMOT_WELD_V 12.0f          // above this WELD_CHECK_MS after opening the relay = welded contact
#define WELD_CHECK_MS 10000UL      // box bleeder (2 x 10k in parallel) discharges the VMOT caps well before this
#define ESTOP_RETRY_MS 200UL
#define ESTOP_TRIES 10

const uint8_t PIN_RELAY_REQ = 4, PIN_NC_SENSE = 5, PIN_NO_SENSE = 6, PIN_LED = 7, PIN_VMOT = A0;

// box fault bits (reported as f=<hex>)
#define BF_ESTOP        0x01   // E-stop was pressed (latched until RESET with the button released)
#define BF_CONTACT      0x02   // NC and NO contacts disagree, or an E-stop wire is broken
#define BF_VMOT_NOT_UP  0x04   // relay closed but motor power did not come up (fuse F2? PSU? relay coil?)
#define BF_WELDED       0x08   // relay opened but motor power is still there (welded contact)
#define BF_VMOT_LOST    0x10   // motor power dropped while on (PSU / fuse / cable)
#define BF_NO_ACK       0x20   // warning: the Mega did not acknowledge the ESTOP frame (it still sees VMOT drop)

AltSoftSerial link;

static bool relay_req = false;
static uint8_t faults = 0;
static uint32_t t_on = 0, t_off = 0, t_low_since = 0, t_nc_open = 0;
static float vmot = 0;
static bool no_pressed = false, nc_closed = false;
static uint8_t no_cnt = 0;

// link state
static bool waiting = false;           // a forwarded request is in flight
static bool waiting_own = false;       // ...and it is our own ESTOP frame (reply is not forwarded)
static uint32_t t_sent = 0;
static char wait_seq[8];
static bool estop_pending = false;
static uint8_t estop_tries = 0;
static uint32_t t_estop_try = 0;

static char rx_usb[160]; static uint8_t n_usb = 0;
static char rx_link[250]; static uint8_t n_link = 0;
static char out[160]; static uint16_t outn = 0;

// ------------------------------------------------------------------ output helpers
static void out_begin(char addr, const char *seq) {
  outn = 0; out[outn++] = '#'; out[outn++] = addr; out[outn++] = ',';
  while (*seq && outn < sizeof(out) - 8) out[outn++] = *seq++;
  out[outn++] = ',';
}
static void out_str(const char *s) { while (*s && outn < sizeof(out) - 8) out[outn++] = *s++; }
static void out_hex8(uint8_t v) { out[outn++] = fm_hex(v >> 4); out[outn++] = fm_hex(v); }
static void out_send_usb() { uint16_t n = fm_finish_frame(out, outn, sizeof(out)); if (n) Serial.write(out, n); }
static void send_evt(const char *what) { out_begin('B', "0"); out_str("EVT,"); out_str(what); out_send_usb(); }

static void send_link_frame(const char *body_with_start) {   // body like "@A,0,ESTOP"
  char b[32]; uint16_t n = strlen(body_with_start); memcpy(b, body_with_start, n);
  n = fm_finish_frame(b, n, sizeof(b)); if (n) link.write(b, n);
}

// ------------------------------------------------------------------ power supervisor
static void relay_off(uint8_t why) {
  if (relay_req) { t_off = millis(); }
  relay_req = false;
  digitalWrite(PIN_RELAY_REQ, LOW);
  if (why) {
    bool fresh = !(faults & why);
    faults |= why;
    if (fresh && (why & (BF_ESTOP | BF_CONTACT | BF_VMOT_LOST))) { estop_pending = true; estop_tries = 0; }
    if (fresh) {
      if (why & BF_ESTOP) send_evt("ESTOP");
      if (why & BF_CONTACT) send_evt("CONTACT");
      if (why & BF_VMOT_NOT_UP) send_evt("VMOT_NOT_UP");
      if (why & BF_VMOT_LOST) send_evt("VMOT_LOST");
    }
  }
}

static void supervise() {
  uint32_t now = millis();
  vmot = analogRead(PIN_VMOT) * (5.0f / 1023.0f) * VMOT_DIV;
  // NO contact: pressed = LOW. Debounce 3 samples (sampled every ~2 ms).
  bool raw_no = digitalRead(PIN_NO_SENSE) == LOW;
  if (raw_no) { if (no_cnt < 3) no_cnt++; } else no_cnt = 0;
  no_pressed = no_cnt >= 3;
  nc_closed = digitalRead(PIN_NC_SENSE) == HIGH;   // only meaningful while relay_req

  if (no_pressed) {
    if (relay_req && nc_closed) faults |= BF_CONTACT;   // NO says pressed but NC still closed
    if (!(faults & BF_ESTOP) || relay_req) relay_off(BF_ESTOP);
  }
  if (relay_req) {
    if (!nc_closed) {                     // NC open while driving: the coil is already cut in hardware
      if (!t_nc_open) t_nc_open = now;
      if (now - t_nc_open > 10) relay_off(BF_ESTOP);
    } else t_nc_open = 0;
    if (now - t_on > VMOT_UP_MS && now - t_on < VMOT_UP_MS + 50 && vmot < VMOT_UP_V) relay_off(BF_VMOT_NOT_UP);
    if (now - t_on > VMOT_UP_MS + 50) {
      if (vmot < VMOT_LOST_V) { if (!t_low_since) t_low_since = now; if (now - t_low_since > 50) relay_off(BF_VMOT_LOST); }
      else t_low_since = 0;
    }
  } else {
    // NC opened (button pressed) but NO never closed within 100 ms: contact / wiring fault
    if (t_nc_open && now - t_nc_open > 100 && !no_pressed) { faults |= BF_CONTACT; t_nc_open = 0; send_evt("CONTACT"); }
    if (t_nc_open && no_pressed) t_nc_open = 0;
    if (now - t_off > WELD_CHECK_MS && vmot > VMOT_WELD_V) { if (!(faults & BF_WELDED)) send_evt("RELAY_WELDED"); faults |= BF_WELDED; }
  }
  // LED: steady = motor power on, slow blink = latched fault (needs RESET), off = off and healthy
  bool led = relay_req ? (vmot > VMOT_UP_V) : (faults ? ((now / 500) & 1) : false);
  digitalWrite(PIN_LED, led ? HIGH : LOW);
}

static uint8_t clear_faults() {         // RESET: clear latched faults whose cause has gone away
  uint8_t keep = 0;
  if (no_pressed) keep |= BF_ESTOP;
  if (!relay_req && millis() - t_off > WELD_CHECK_MS && vmot > VMOT_WELD_V) keep |= BF_WELDED;
  faults &= keep;
  if (!faults) { estop_pending = false; }
  return faults;
}

static void power_on(const char *seq) {
  out_begin('B', seq);
  if (relay_req) { out_str("OK"); out_send_usb(); return; }
  if (no_pressed) { out_str("ERR,ESTOP_PRESSED"); out_send_usb(); return; }
  if (faults) { out_str("ERR,FAULT,"); out_hex8(faults); out_send_usb(); return; }
  relay_req = true; t_on = millis(); t_low_since = 0; t_nc_open = 0;
  digitalWrite(PIN_RELAY_REQ, HIGH);
  delay(20);                                         // let IN1 settle, then check the NC contact is closed
  if (digitalRead(PIN_NC_SENSE) != HIGH) {
    relay_off(BF_CONTACT);
    out_str("ERR,NC_OPEN"); out_send_usb(); return;  // button half-pressed or an E-stop wire is broken
  }
  out_str("OK"); out_send_usb();
}

static void status(const char *seq) {
  char v[10];
  out_begin('B', seq);
  out_str("OK,relay="); out_str(relay_req ? "1" : "0");
  out_str(",estop="); out_str(no_pressed ? "1" : "0");
  out_str(",nc="); out_str(relay_req ? (nc_closed ? "1" : "0") : "-");
  out_str(",vm="); dtostrf(vmot, 1, 1, v); out_str(v);
  out_str(",f="); out_hex8(faults);
  out_send_usb();
}

// ------------------------------------------------------------------ host requests
static void handle_local(char *p) {     // p = "B,<seq>,<CMD>[,args]" (CRC already checked, '*' removed)
  char *save; strtok_r(p, ",", &save);
  char *seq = strtok_r(NULL, ",", &save);
  char *cmd = strtok_r(NULL, ",", &save);
  char *a1 = strtok_r(NULL, ",", &save);
  if (!seq || !cmd) return;
  if (!strcmp(cmd, "PING")) { out_begin('B', seq); out_str("OK,fw=" FW_VERSION ",proto=1"); out_send_usb(); return; }
  if (!strcmp(cmd, "STATUS")) { status(seq); return; }
  if (!strcmp(cmd, "POWER") && a1 && !strcmp(a1, "ON")) { power_on(seq); return; }
  if (!strcmp(cmd, "POWER") && a1 && !strcmp(a1, "OFF")) { relay_off(0); out_begin('B', seq); out_str("OK"); out_send_usb(); return; }
  if (!strcmp(cmd, "RESET")) { uint8_t f = clear_faults(); out_begin('B', seq); out_str("OK,f="); out_hex8(f); out_send_usb(); return; }
  out_begin('B', seq); out_str("ERR,UNKNOWN"); out_send_usb();
}

static void host_line(char *line, uint8_t n) {
  if (n < 9 || line[0] != '@' || line[2] != ',') return;
  char addr = line[1];
  if (addr == 'A') {
    // forward the frame unchanged (CRC is end-to-end between host and Mega)
    char seq[8]; uint8_t k = 0;
    for (uint8_t i = 3; i < n && line[i] != ',' && k < 7; i++) seq[k++] = line[i];
    seq[k] = 0;
    if (waiting) { out_begin('A', seq); out_str("ERR,LINK_BUSY"); out_send_usb(); return; }
    link.write(line, n); link.write('\n');
    strcpy(wait_seq, seq); waiting = true; waiting_own = false; t_sent = millis();
    return;
  }
  if (addr == 'B') {
    char *p; uint16_t pl;
    if (fm_check_frame(line, n, '@', &p, &pl)) handle_local(p);
  }
}

static void link_line(char *line, uint8_t n) {
  if (n < 9 || line[0] != '#') return;             // '@' lines are our own echo / other traffic: ignore
  if (!waiting) return;                            // late reply after a timeout: drop
  if (waiting_own) {                               // reply to our ESTOP frame
    char *p; uint16_t pl;
    if (fm_check_frame(line, n, '#', &p, &pl)) { estop_pending = false; faults &= ~BF_NO_ACK; }
    waiting = false; return;
  }
  Serial.write(line, n); Serial.write('\n');       // host checks the CRC
  waiting = false;
}

static void poll(Stream &s, char *buf, uint8_t &n, uint8_t cap, bool from_host) {
  while (s.available()) {
    char c = (char)s.read();
    if (c == '\n' || c == '\r') {
      if (n) { buf[n] = 0; if (from_host) host_line(buf, n); else link_line(buf, n); }
      n = 0;
    } else if (n < cap - 1) buf[n++] = c; else n = 0;
  }
}

void setup() {
  pinMode(PIN_RELAY_REQ, OUTPUT); digitalWrite(PIN_RELAY_REQ, LOW);   // power stays off after any reset
  pinMode(PIN_NC_SENSE, INPUT);
  pinMode(PIN_NO_SENSE, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(USB_BAUD);
  link.begin(LINK_BAUD);
  t_off = millis();
}

void loop() {
  static uint32_t t_sup = 0;
  poll(Serial, rx_usb, n_usb, sizeof(rx_usb), true);
  poll(link, rx_link, n_link, sizeof(rx_link), false);
  uint32_t now = millis();
  if (now - t_sup >= 2) { t_sup = now; supervise(); }
  if (waiting && now - t_sent > REPLY_TIMEOUT_MS) {
    waiting = false;
    if (!waiting_own) { out_begin('A', wait_seq); out_str("ERR,LINK_TIMEOUT"); out_send_usb(); }
  }
  if (estop_pending && !waiting && now - t_estop_try > ESTOP_RETRY_MS) {
    if (estop_tries >= ESTOP_TRIES) { estop_pending = false; faults |= BF_NO_ACK; send_evt("ESTOP_NO_ACK"); }
    else {
      send_link_frame("@A,0,ESTOP");
      estop_tries++; t_estop_try = now; waiting = true; waiting_own = true; t_sent = now;
    }
  }
}
