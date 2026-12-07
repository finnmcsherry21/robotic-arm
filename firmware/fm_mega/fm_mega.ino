// FM-6 motion sketch for the Arduino Mega 2560 in the base.
// Talks plain text over USB (115200) to the control page. Also listens on
// Serial1 (38400), which is the RS-485 plug on the base, in case a wire
// adapter is used instead of the Mega's own USB socket.
//
// This build is open-loop. It does not read the AS5600 encoders.
// When the board starts, every joint reads 0 degrees — straight up.
// Stand the arm straight up before you apply motor power, or send ZERO
// while the motors are off and the arm is straight up.
//
// Drivers: CNC Shield V3 on the Mega, A4988 in every slot, plus one more
// A4988 for J5. Set all microstep jumpers (MS1, MS2, MS3) so the drivers
// are in 1/16 step. J4 uses the shield's A axis: jumper it to D12 / D13.
//
//   J1 base, 17HS16, belt 20T to 120T (6:1)     shield X   STEP D2  DIR D5
//   J2 shoulder, 17HS16, 20:1 cycloid            shield Y   STEP D3  DIR D6
//   J3 elbow, 17HS16, 20:1 cycloid               shield Z   STEP D4  DIR D7
//   J4 wrist pitch, 17HS08 pancake, 20:1         shield A   STEP D12 DIR D13
//   J5 wrist yaw, 17HS08 pancake, 20:1           proto      STEP D22 DIR D23 EN D24
//   Shield enable (J1–J4, active low) D8
//   J6 wrist roll, MG996R, 54T gear on 46T       servo D44
//   Gripper, MG996R, rack and pinion             servo D45
//   End switches (NC to ground, optional): J1 D9, J2 D10, J3 D11
//   Motor-voltage sense A8, 100k over 10k
//
// Currents (peak, set with the A4988 pot, not by this sketch):
//   J1 and J2 1.2 A, J3 1.5 A, J4 and J5 1.0 A.
//
// If a joint turns the wrong way, flip its entry in DIR_SIGN and upload again.
//
// Commands, one per line:
//   PING
//   ENABLE / DISABLE / ESTOP / RESET / STOP / ZERO
//   SPEED <1-100>     ACCEL <1-100>
//   MOVE <j1> <j2> <j3> <j4> <j5> <j6>     degrees
//   GRIP <mm>         10 to 90, distance between the pads
//   POS?              STATUS?
// Replies: PONG, OK, POS, STAT, or ERR <reason>.

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <util/atomic.h>

static const float STEPS_PER_DEG[5] = {
  53.333333f, 177.777778f, 177.777778f, 177.777778f, 177.777778f
};
static const float LO_DEG[5] = {-150.f, -80.f, -110.f, -70.f, -95.f};
static const float HI_DEG[5] = {150.f, 110.f, 110.f, 85.f, 70.f};
static const float VMAX_DEG[5] = {30.f, 18.f, 30.f, 45.f, 45.f};
static const float ACC_DEG[5] = {30.f, 36.f, 60.f, 90.f, 90.f};
// +1: DIR pin HIGH moves the joint in the positive direction (same as the page).
static const int8_t DIR_SIGN[5] = {1, 1, 1, 1, 1};

static const float J6_LO = -60.f, J6_HI = 60.f, J6_VMAX = 60.f;
static const float J6_US_CENTER = 1500.f, J6_US_PER_DEG = 7.0988f;
static const float GRIP_LO = 10.f, GRIP_HI = 90.f, GRIP_VMAX = 160.f;
static const float TICK_HZ = 20000.f;
static const float STEP_RATE_CAP = 8000.f;

static const uint8_t PIN_LIM[3] = {9, 10, 11};

enum RunState : uint8_t { ST_DISABLED, ST_ENABLED, ST_ESTOP };

static RunState state = ST_DISABLED;
static int speed_pct = 40;
static int accel_pct = 60;
static uint32_t last_rx = 0;
static bool timeout_sent = false;
static bool servos_on = false;

static float target_deg[5];
static int32_t target_steps[5];
static float v_sps[5];
static float j6_pos = 0.f, j6_cmd = 0.f;
static float grip_pos = 36.f, grip_cmd = 36.f;

static volatile int32_t g_pos[5];
static volatile uint16_t g_acc[5];
static volatile uint16_t g_inc[5];
static volatile int8_t g_want[5];
static int8_t g_have[5];

static bool lim_watch[3];
static uint8_t lim_count[3];

struct PortBuf {
  Stream *port;
  char line[88];
  uint8_t n;
};
static PortBuf usb = {&Serial, {0}, 0};
static PortBuf bus = {&Serial1, {0}, 0};
static Stream *reply_port = &Serial;

static int32_t iround(float x) {
  return (int32_t)(x >= 0.f ? x + 0.5f : x - 0.5f);
}

static void reply(const char *msg) {
  if (reply_port) reply_port->println(msg);
}

static int32_t read_pos(uint8_t i) {
  int32_t p;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { p = g_pos[i]; }
  return p;
}

static void write_dir(uint8_t i, bool high) {
  switch (i) {
    case 0: if (high) PORTE |= _BV(3); else PORTE &= ~_BV(3); break;  // D5
    case 1: if (high) PORTH |= _BV(3); else PORTH &= ~_BV(3); break;  // D6
    case 2: if (high) PORTH |= _BV(4); else PORTH &= ~_BV(4); break;  // D7
    case 3: if (high) PORTB |= _BV(7); else PORTB &= ~_BV(7); break;  // D13
    default: if (high) PORTA |= _BV(1); else PORTA &= ~_BV(1); break; // D23
  }
}

static void energize(bool on) {
  // A4988 enable is active low. D8 = PH5 (shield), D24 = PA2 (J5).
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (on) {
      PORTH &= ~_BV(5);
      PORTA &= ~_BV(2);
    } else {
      PORTH |= _BV(5);
      PORTA |= _BV(2);
    }
  }
}

// Timer5 hardware PWM, 50 Hz. D44 (OC5C) is J6, D45 (OC5B) is the gripper.
// Prescale 8 → 0.5 µs per tick. A 20 ms frame is 40000 ticks.
static void servos_begin() {
  DDRL |= _BV(5) | _BV(4);
  PORTL &= ~(_BV(5) | _BV(4));
  TCCR5A = 0;
  TCCR5B = 0;
  TCNT5 = 0;
  ICR5 = 39999;
  OCR5C = 3000;
  OCR5B = 3000;
  TCCR5A = _BV(WGM51);
  TCCR5B = _BV(WGM53) | _BV(WGM52) | _BV(CS51);
}

static void attach_servos() {
  if (servos_on) return;
  TCCR5A = (uint8_t)(_BV(COM5B1) | _BV(COM5C1) | _BV(WGM51));
  servos_on = true;
  write_servos();
}

static void detach_servos() {
  if (!servos_on) return;
  TCCR5A = _BV(WGM51);
  PORTL &= ~(_BV(5) | _BV(4));
  servos_on = false;
}

static void write_servos() {
  if (!servos_on) return;
  int us = (int)(J6_US_CENTER + j6_pos * J6_US_PER_DEG);
  if (us < 800) us = 800;
  if (us > 2300) us = 2300;
  OCR5C = (uint16_t)(us * 2);
  float t = (grip_pos - GRIP_LO) / (GRIP_HI - GRIP_LO);
  int gu = (int)(1000.f + t * 1000.f);
  if (gu < 800) gu = 800;
  if (gu > 2200) gu = 2200;
  OCR5B = (uint16_t)(gu * 2);
}

static void hold_here() {
  for (uint8_t i = 0; i < 5; i++) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { g_inc[i] = 0; }
    int32_t p = read_pos(i);
    target_steps[i] = p;
    target_deg[i] = p / STEPS_PER_DEG[i];
    v_sps[i] = 0.f;
    g_want[i] = 0;
  }
  j6_cmd = j6_pos;
  grip_cmd = grip_pos;
}

static void do_estop() {
  energize(false);
  detach_servos();
  hold_here();
  state = ST_ESTOP;
}

static bool joints_ok(const float j[6], char *bad) {
  for (uint8_t i = 0; i < 5; i++) {
    if (j[i] < LO_DEG[i] - 0.05f || j[i] > HI_DEG[i] + 0.05f) {
      bad[0] = 'J';
      bad[1] = '1' + i;
      bad[2] = 0;
      return false;
    }
  }
  if (j[5] < J6_LO - 0.05f || j[5] > J6_HI + 0.05f) {
    bad[0] = 'J';
    bad[1] = '6';
    bad[2] = 0;
    return false;
  }
  return true;
}

static void send_pos() {
  char b[96];
  char n[8][16];
  for (uint8_t i = 0; i < 5; i++) dtostrf(read_pos(i) / STEPS_PER_DEG[i], 0, 2, n[i]);
  dtostrf(j6_pos, 0, 2, n[5]);
  dtostrf(grip_pos, 0, 1, n[6]);
  snprintf(b, sizeof b, "POS %s %s %s %s %s %s %s", n[0], n[1], n[2], n[3], n[4], n[5], n[6]);
  reply(b);
}

static bool is_moving() {
  for (uint8_t i = 0; i < 5; i++) {
    int32_t err = target_steps[i] - read_pos(i);
    if (err > 1 || err < -1 || v_sps[i] > 8.f || v_sps[i] < -8.f) return true;
  }
  if (j6_cmd - j6_pos > 0.25f || j6_pos - j6_cmd > 0.25f) return true;
  if (grip_cmd - grip_pos > 0.4f || grip_pos - grip_cmd > 0.4f) return true;
  return false;
}

static float vmot_volts() {
  return analogRead(A8) * (5.0f / 1023.0f) * 11.0f;
}

static void send_stat() {
  const char *name = "DISABLED";
  if (state == ST_ENABLED) name = "ENABLED";
  else if (state == ST_ESTOP) name = "ESTOP";
  char vb[12];
  dtostrf(vmot_volts(), 0, 1, vb);
  char b[48];
  snprintf(b, sizeof b, "STAT %s %d %s", name, is_moving() ? 1 : 0, vb);
  reply(b);
}

static void handle(char *s) {
  last_rx = millis();
  timeout_sent = false;
  while (*s == ' ') s++;
  for (char *p = s; *p; p++) {
    if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 32);
  }
  while (*s && s[strlen(s) - 1] == ' ') s[strlen(s) - 1] = 0;

  if (!strcmp(s, "PING")) { reply("PONG fm-mega 1.0"); return; }
  if (!strcmp(s, "POS?")) { send_pos(); return; }
  if (!strcmp(s, "STATUS?")) { send_stat(); return; }
  if (!strcmp(s, "ESTOP")) { do_estop(); reply("OK"); return; }
  if (!strcmp(s, "STOP")) { hold_here(); reply("OK"); return; }
  if (!strcmp(s, "RESET")) {
    if (state == ST_ESTOP) state = ST_DISABLED;
    reply("OK");
    return;
  }
  if (!strcmp(s, "DISABLE")) {
    energize(false);
    detach_servos();
    hold_here();
    if (state != ST_ESTOP) state = ST_DISABLED;
    reply("OK");
    return;
  }
  if (!strcmp(s, "ENABLE")) {
    if (state == ST_ESTOP) { reply("ERR ESTOP"); return; }
    for (uint8_t i = 0; i < 3; i++) {
      if (lim_watch[i] && digitalRead(PIN_LIM[i]) == HIGH) {
        reply("ERR LIMIT");
        return;
      }
    }
    energize(true);
    attach_servos();
    state = ST_ENABLED;
    reply("OK");
    return;
  }
  if (!strcmp(s, "ZERO")) {
    if (state == ST_ENABLED) { reply("ERR DISABLE_FIRST"); return; }
    if (is_moving()) { reply("ERR BUSY"); return; }
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      for (uint8_t i = 0; i < 5; i++) {
        g_inc[i] = 0;
        g_pos[i] = 0;
        g_acc[i] = 0;
      }
    }
    for (uint8_t i = 0; i < 5; i++) {
      target_steps[i] = 0;
      target_deg[i] = 0.f;
      v_sps[i] = 0.f;
    }
    j6_pos = 0.f;
    j6_cmd = 0.f;
    reply("OK");
    return;
  }
  if (!strncmp(s, "SPEED ", 6)) {
    int n = atoi(s + 6);
    if (n < 1 || n > 100) { reply("ERR ARGS"); return; }
    speed_pct = n;
    reply("OK");
    return;
  }
  if (!strncmp(s, "ACCEL ", 6)) {
    int n = atoi(s + 6);
    if (n < 1 || n > 100) { reply("ERR ARGS"); return; }
    accel_pct = n;
    reply("OK");
    return;
  }
  if (!strncmp(s, "GRIP ", 5)) {
    if (state != ST_ENABLED) { reply("ERR DISABLED"); return; }
    float mm = atof(s + 5);
    if (mm < GRIP_LO - 0.05f || mm > GRIP_HI + 0.05f) { reply("ERR LIMIT GRIP"); return; }
    grip_cmd = mm;
    reply("OK");
    return;
  }
  if (!strncmp(s, "MOVE ", 5)) {
    if (state != ST_ENABLED) { reply("ERR DISABLED"); return; }
    float j[6];
    int got = sscanf(s + 5, "%f %f %f %f %f %f", &j[0], &j[1], &j[2], &j[3], &j[4], &j[5]);
    if (got != 6) { reply("ERR ARGS"); return; }
    char bad[4];
    if (!joints_ok(j, bad)) {
      char b[24];
      snprintf(b, sizeof b, "ERR LIMIT %s", bad);
      reply(b);
      return;
    }
    for (uint8_t i = 0; i < 5; i++) {
      target_deg[i] = j[i];
      target_steps[i] = iround(j[i] * STEPS_PER_DEG[i]);
    }
    j6_cmd = j[5];
    reply("OK");
    return;
  }
  reply("ERR UNKNOWN");
}

static void poll(PortBuf &pb) {
  while (pb.port->available()) {
    char c = (char)pb.port->read();
    if (c == '\r') continue;
    if (c == '\n') {
      pb.line[pb.n] = 0;
      if (pb.n) {
        reply_port = pb.port;
        handle(pb.line);
      }
      pb.n = 0;
      return;
    }
    if (pb.n < sizeof(pb.line) - 1) pb.line[pb.n++] = c;
    else pb.n = 0;
  }
}

static void ramp_to(float *pos, float cmd, float vmax, float dt) {
  float step = vmax * (speed_pct / 100.f) * dt;
  if (step < 1e-4f) step = 1e-4f;
  float d = cmd - *pos;
  if (d > step) d = step;
  if (d < -step) d = -step;
  *pos += d;
}

static void plan(float dt) {
  const float sp = speed_pct / 100.f;
  const float ap = accel_pct / 100.f;
  for (uint8_t i = 0; i < 5; i++) {
    if (state != ST_ENABLED) {
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { g_inc[i] = 0; }
      v_sps[i] = 0.f;
      continue;
    }
    int32_t pos = read_pos(i);
    float err = (float)(target_steps[i] - pos);
    float vmax = VMAX_DEG[i] * sp * STEPS_PER_DEG[i];
    if (vmax > STEP_RATE_CAP) vmax = STEP_RATE_CAP;
    float acc = ACC_DEG[i] * ap * STEPS_PER_DEG[i];
    if (acc < 1.f) acc = 1.f;
    float ad = acc * dt;
    float v = v_sps[i];
    if (err > -0.5f && err < 0.5f && v > -ad && v < ad) {
      v = 0.f;
    } else if (err * v < 0.f) {
      v += (v > 0.f ? -ad : ad);
    } else {
      float stop = (v * v) / (2.f * acc);
      if ((err > 0.f && err <= stop) || (err < 0.f && -err <= stop)) {
        v += (v > 0.f ? -ad : ad);
        if (err > 0.f && v < 0.f) v = 0.f;
        if (err < 0.f && v > 0.f) v = 0.f;
      } else {
        float want = (err >= 0.f ? vmax : -vmax);
        if (v < want) v = fminf(want, v + ad);
        else v = fmaxf(want, v - ad);
      }
    }
    if (v * dt > err && err >= 0.f) v = err / dt;
    if (v * dt < err && err <= 0.f) v = err / dt;
    v_sps[i] = v;

    int8_t dir = 0;
    if (v > 0.5f) dir = 1;
    else if (v < -0.5f) dir = -1;
    float mag = fabsf(v);
    if (mag > STEP_RATE_CAP) mag = STEP_RATE_CAP;
    uint16_t inc = (uint16_t)(mag / TICK_HZ * 65536.f);
    if (dir == 0) inc = 0;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      g_want[i] = dir;
      g_inc[i] = inc;
    }
  }
  if (state == ST_ENABLED) {
    ramp_to(&j6_pos, j6_cmd, J6_VMAX, dt);
    ramp_to(&grip_pos, grip_cmd, GRIP_VMAX, dt);
    write_servos();
  }
}

static void check_limits() {
  if (state != ST_ENABLED) {
    lim_count[0] = lim_count[1] = lim_count[2] = 0;
    return;
  }
  for (uint8_t i = 0; i < 3; i++) {
    if (!lim_watch[i]) continue;
    if (digitalRead(PIN_LIM[i]) == HIGH) {
      if (++lim_count[i] >= 6) {
        do_estop();
        char b[16];
        snprintf(b, sizeof b, "ERR LIMIT J%u", (unsigned)(i + 1));
        Serial.println(b);
        Serial1.println(b);
        return;
      }
    } else {
      lim_count[i] = 0;
    }
  }
}

static void check_timeout() {
  if (state != ST_ENABLED) return;
  if (millis() - last_rx < 3000ul) return;
  if (!is_moving()) return;
  hold_here();
  if (!timeout_sent) {
    Serial.println("ERR TIMEOUT");
    timeout_sent = true;
  }
}

ISR(TIMER1_COMPA_vect) {
  uint8_t pulseE = 0, pulseG = 0, pulseB = 0, pulseA = 0;
  for (uint8_t i = 0; i < 5; i++) {
    int8_t want = g_want[i];
    if (want != 0 && want != g_have[i]) {
      bool high = (want > 0) == (DIR_SIGN[i] > 0);
      write_dir(i, high);
      g_have[i] = want;
      g_acc[i] = 0;
      continue;
    }
    uint16_t inc = g_inc[i];
    if (inc == 0 || want == 0) continue;
    uint16_t prev = g_acc[i];
    uint16_t next = (uint16_t)(prev + inc);
    g_acc[i] = next;
    if (next >= prev) continue;  // accumulator did not wrap: not a step yet
    g_pos[i] += want;
    if (i == 0) pulseE |= _BV(4);       // D2 PE4
    else if (i == 1) pulseE |= _BV(5);  // D3 PE5
    else if (i == 2) pulseG |= _BV(5);  // D4 PG5
    else if (i == 3) pulseB |= _BV(6);  // D12 PB6
    else pulseA |= _BV(0);              // D22 PA0
  }
  if (pulseE) PORTE |= pulseE;
  if (pulseG) PORTG |= pulseG;
  if (pulseB) PORTB |= pulseB;
  if (pulseA) PORTA |= pulseA;
  if (pulseE | pulseG | pulseB | pulseA) {
    // ~2 µs high, above the A4988's 1 µs minimum pulse.
    for (uint8_t d = 0; d < 32; d++) __asm__ __volatile__("nop");
    PORTE &= ~(_BV(4) | _BV(5));
    PORTG &= ~_BV(5);
    PORTB &= ~_BV(6);
    PORTA &= ~_BV(0);
  }
}

static void start_step_timer() {
  // 16 MHz / 8 / 100 = 20 kHz.
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = 99;
  TCCR1B = (uint8_t)(_BV(WGM12) | _BV(CS11));
  TIMSK1 = _BV(OCIE1A);
}

void setup() {
  for (uint8_t i = 0; i < 5; i++) {
    g_pos[i] = 0;
    g_acc[i] = 0;
    g_inc[i] = 0;
    g_want[i] = 0;
    g_have[i] = 0;
    target_deg[i] = 0.f;
    target_steps[i] = 0;
    v_sps[i] = 0.f;
  }
  // Step pins as outputs, held low. Dir pins as outputs.
  DDRE |= _BV(4) | _BV(5) | _BV(3);
  DDRG |= _BV(5);
  DDRB |= _BV(6) | _BV(7);
  DDRA |= _BV(0) | _BV(1) | _BV(2);
  DDRH |= _BV(3) | _BV(4) | _BV(5);
  PORTE &= ~(_BV(4) | _BV(5));
  PORTG &= ~_BV(5);
  PORTB &= ~_BV(6);
  PORTA &= ~_BV(0);
  energize(false);

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(PIN_LIM[i], INPUT_PULLUP);
  }
  delay(4);
  for (uint8_t i = 0; i < 3; i++) {
    // A closed switch (or a jumper) reads low. An open pin is ignored,
    // so missing J2/J3 switches do not lock the arm.
    lim_watch[i] = digitalRead(PIN_LIM[i]) == LOW;
  }

  servos_begin();
  Serial.begin(115200);
  Serial1.begin(38400);
  start_step_timer();
  last_rx = millis();
  Serial.println("READY fm-mega 1.0");
}

void loop() {
  poll(usb);
  poll(bus);
  static uint32_t next = 0;
  uint32_t now = millis();
  if ((int32_t)(now - next) >= 0) {
    next = now + 2;
    plan(0.002f);
    check_limits();
    check_timeout();
  }
}
