// FM arm - Arduino Mega 2560 motion controller (lives in the arm base).
// Talks to the host over RS-485 (Serial1, via the box Nano bridge) or directly over USB (Serial).
// Protocol: release/docs/protocol.md. Safety behaviour: release/docs/electrical-design.md section 7.
//
// Pin map (Arduino numbers; CNC Shield V3.00 on top of the Mega):
//   J1 shield X : STEP D2  DIR D5   | J2 shield Y : STEP D3  DIR D6   | J3 shield Z : STEP D4 DIR D7
//   J4 shield A : STEP D12 DIR D13 (A-axis jumpers on D12/D13)       | J5 proto A4988: STEP D22 DIR D23 EN D24
//   Shield EN (all 4 slots) D8 (active LOW; the shield pulls it HIGH)
//   Limit loops (two NC switches in series to GND): J1 D9 (X-), J2 D10 (Y-), J3 D11 (Z-)
//   Servos: J6 roll D44 (OC5C), gripper D45 (OC5B) - hardware PWM on Timer5
//   VMOT sense A8 (100k / 10k divider), RS-485 Serial1 TX1 D18 / RX1 D19, I2C D20/D21 -> TCA9548A 0x70
#include <Wire.h>
#include <EEPROM.h>
#include <util/atomic.h>
#include <FmProto.h>
#include "joint_config.h"

#define FW_VERSION "fm-mega-1.0.0"
#define PROTO_VERSION 1
#define LINK_BAUD 38400UL
#define USB_BAUD 115200UL
#define TICK_HZ 30000UL               // step ISR rate (Timer1 CTC). 10 kHz and 7.5 kHz divide it exactly (3 and 4 ticks)
#define PLAN_MS 2                     // planner / safety period
#define ENC_ADDR 0x36                 // AS5600
#define MUX_ADDR 0x70                 // TCA9548A (A0..A2 low)
#define VMOT_DIV 11.0f                // (100k + 10k) / 10k
#define VMOT_OK_V 20.0f
#define VMOT_LOST_V 16.0f
#define HOST_TIMEOUT_MS 2000UL
#define DIAG_MAX_RATE 1000            // Hz, raw jog in DIAG mode
#define DIAG_MAX_STEPS 4000L

// ------------------------------------------------------------------ state
enum State : uint8_t { ST_BOOT = 0, ST_DISABLED, ST_ENABLED, ST_ESTOP, ST_FAULT, ST_DIAG };
static const char *STATE_NAME[] = {"BOOT", "DISABLED", "ENABLED", "ESTOP", "FAULT", "DIAG"};

#define F_ESTOP        0x0001   // motor power lost while enabled, or ESTOP frame from the box
#define F_VMOT_LOW     0x0002   // ENABLE refused: no motor power
#define F_ENC_COMM     0x0004   // I2C error / timeout on an encoder
#define F_ENC_MAGNET   0x0008   // AS5600 magnet not detected / too weak / too strong
#define F_ENC_JUMP     0x0010   // implausible encoder jump
#define F_FOLLOW       0x0020   // encoder and step count disagree by more than follow_err (lost steps / slip / stall)
#define F_LIMIT        0x0040   // over-travel switch open (or its wire broken)
#define F_HOST_TIMEOUT 0x0080   // warning: motion stopped because the host went quiet
#define F_NOT_CAL      0x0100   // encoder zero / direction calibration not stored
#define F_EEPROM       0x0200   // stored calibration failed its CRC
#define FAULT_LATCHING (F_ESTOP | F_ENC_COMM | F_ENC_MAGNET | F_ENC_JUMP | F_FOLLOW | F_LIMIT)

static volatile uint8_t g_state = ST_BOOT;
static uint16_t g_faults = 0;
static uint8_t g_fault_joints = 0;   // bit i = joint i+1 involved

// ------------------------------------------------------------------ calibration (EEPROM)
struct Cal {
  uint32_t magic;          // 'FMC1'
  uint16_t zero[N_STEPPERS];   // AS5600 raw count at the CAD zero pose
  int8_t msign[N_STEPPERS];    // +1: DIR pin HIGH moves the joint in its + direction
  int8_t esign[N_STEPPERS];    // +1: encoder raw count increases when the joint moves +
  uint16_t j6_center_us;
  uint16_t j6_us_per_deg_x100;
  uint16_t grip_closed_us;
  uint16_t grip_open_us;
  uint8_t calibrated;      // set by CAL,DONE
  uint16_t crc;
};
static Cal cal;
#define CAL_MAGIC 0x31434D46UL

static void cal_defaults() {
  cal.magic = CAL_MAGIC;
  for (uint8_t i = 0; i < N_STEPPERS; i++) { cal.zero[i] = 0; cal.msign[i] = 1; cal.esign[i] = 1; }
  cal.j6_center_us = JC_J6_US_CENTER;
  cal.j6_us_per_deg_x100 = (uint16_t)(JC_J6_US_PER_DEG * 100.0f + 0.5f);
  cal.grip_closed_us = JC_GRIP_US_CLOSED;
  cal.grip_open_us = JC_GRIP_US_OPEN;
  cal.calibrated = 0;
}
static uint16_t cal_crc() { return fm_crc16((const char *)&cal, sizeof(Cal) - 2); }
static void cal_load() {
  EEPROM.get(0, cal);
  if (cal.magic != CAL_MAGIC || cal.crc != cal_crc()) {
    bool was_written = (cal.magic == CAL_MAGIC);
    cal_defaults();
    if (was_written) g_faults |= F_EEPROM;
  }
  if (!cal.calibrated) g_faults |= F_NOT_CAL;
}
static void cal_save() { cal.crc = cal_crc(); EEPROM.put(0, cal); }

// ------------------------------------------------------------------ step generation
// Shared with the ISR. Positions/targets in motor microsteps (signed, + = joint + direction).
// The ISR only counts down a_left (steps it may still issue in direction a_dir). Position is kept by the
// main loop as a_base + a_dir * (a_load - a_left). This keeps 32-bit maths out of the 30 kHz interrupt.
static int32_t a_base[N_STEPPERS];             // position when a_left was last loaded (main loop only)
static uint16_t a_load[N_STEPPERS];            // value a_left was loaded with (main loop only)
static volatile uint16_t a_left[N_STEPPERS];   // steps the ISR may still issue
static int32_t a_tgt[N_STEPPERS];              // target position (main loop only)
static volatile uint16_t a_rate[N_STEPPERS];   // Q16 steps per tick (65536 = one step every tick)
static uint16_t a_acc[N_STEPPERS];
static int8_t a_dir[N_STEPPERS];               // logical direction of the steps being issued
static volatile uint16_t isr_max_cycles = 0;   // compare match -> ISR end (includes waiting behind other interrupts)
static volatile uint16_t isr_body_max = 0;     // ISR body only

// direct port access (Mega 2560)
#define STEP_J1_PORT PORTE
#define STEP_J1_BIT 4    // D2 = PE4
#define STEP_J2_PORT PORTE
#define STEP_J2_BIT 5    // D3 = PE5
#define STEP_J3_PORT PORTG
#define STEP_J3_BIT 5    // D4 = PG5
#define STEP_J4_PORT PORTB
#define STEP_J4_BIT 6    // D12 = PB6
#define STEP_J5_PORT PORTA
#define STEP_J5_BIT 0    // D22 = PA0

static const uint8_t PIN_STEP[N_STEPPERS] = {2, 3, 4, 12, 22};
static const uint8_t PIN_DIR[N_STEPPERS] = {5, 6, 7, 13, 23};
static const uint8_t PIN_EN_SHIELD = 8, PIN_EN_J5 = 24;
static const uint8_t PIN_LIM[3] = {9, 10, 11};
static const uint8_t PIN_SERVO_J6 = 44, PIN_SERVO_GRIP = 45;
static const uint8_t PIN_VMOT = A8;

#define AXIS_TICK(i, PORTX, BITX)                                              \
  if (a_rate[i]) {                                                             \
    uint16_t o_ = a_acc[i];                                                    \
    uint16_t n_ = o_ + a_rate[i];                                              \
    a_acc[i] = n_;                                                             \
    if (n_ < o_) {                                                             \
      uint16_t l_ = a_left[i];                                                 \
      if (l_) { PORTX |= _BV(BITX); a_left[i] = l_ - 1; }                      \
    }                                                                          \
  }

ISR(TIMER1_COMPA_vect) {
  uint16_t t0 = TCNT1;
  // end the pulses started one tick (33 us) ago - A4988 needs >= 1 us high / low
  STEP_J1_PORT &= ~(_BV(STEP_J1_BIT) | _BV(STEP_J2_BIT));
  STEP_J3_PORT &= ~_BV(STEP_J3_BIT);
  STEP_J4_PORT &= ~_BV(STEP_J4_BIT);
  STEP_J5_PORT &= ~_BV(STEP_J5_BIT);
  AXIS_TICK(0, STEP_J1_PORT, STEP_J1_BIT)
  AXIS_TICK(1, STEP_J2_PORT, STEP_J2_BIT)
  AXIS_TICK(2, STEP_J3_PORT, STEP_J3_BIT)
  AXIS_TICK(3, STEP_J4_PORT, STEP_J4_BIT)
  AXIS_TICK(4, STEP_J5_PORT, STEP_J5_BIT)
  uint16_t t = TCNT1;   // cycles since the compare match (timer runs at F_CPU)
  if (t > isr_max_cycles) isr_max_cycles = t;
  if ((uint16_t)(t - t0) > isr_body_max) isr_body_max = t - t0;
}

static void timer1_start() {
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS10);          // CTC, clk/1
  OCR1A = (uint16_t)(F_CPU / TICK_HZ - 1);  // 532
  TCNT1 = 0;
  TIMSK1 = _BV(OCIE1A);
}

// ------------------------------------------------------------------ planner (integer, runs every PLAN_MS)
static int32_t p_v[N_STEPPERS];        // signed velocity, steps/s
static int32_t p_vlim[N_STEPPERS];     // steps/s for the current move
static int32_t p_alim[N_STEPPERS];     // steps/s^2 for the current move
static int32_t p_vmin[N_STEPPERS];
static uint8_t moving_mask = 0;

static int32_t pos_now(uint8_t i) {
  uint16_t l; ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { l = a_left[i]; }
  return a_base[i] + (int32_t)a_dir[i] * (int32_t)(uint16_t)(a_load[i] - l);
}
static inline int32_t tgt_now(uint8_t i) { return a_tgt[i]; }
// fold issued steps into a_base, then allow the ISR up to 65535 more steps toward the target
static void reload(uint8_t i) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    uint16_t l = a_left[i];
    a_base[i] += (int32_t)a_dir[i] * (int32_t)(uint16_t)(a_load[i] - l);
    int32_t d = a_tgt[i] - a_base[i];
    if (a_dir[i] < 0) d = -d;
    uint16_t n = d <= 0 ? 0 : (d > 65535L ? 65535U : (uint16_t)d);
    a_load[i] = n; a_left[i] = n;
  }
}
static void set_target(uint8_t i, int32_t t) { a_tgt[i] = t; reload(i); }
static void set_pos(uint8_t i, int32_t p) {   // redefine where the axis is (encoder sync); target unchanged
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { a_left[i] = 0; a_load[i] = 0; a_base[i] = p; }
  reload(i);
}

static void set_dir_pin(uint8_t i, int8_t logical) {
  int8_t phys = logical * cal.msign[i];
  digitalWrite(PIN_DIR[i], phys > 0 ? HIGH : LOW);
  reload(i);            // fold steps issued in the old direction into a_base
  a_dir[i] = logical;   // changed only while rate == 0 (planner guarantees), so DIR setup time >= 2 ms
  reload(i);
}

static void set_rate(uint8_t i, int32_t v_abs) {
  uint32_t r = ((uint32_t)v_abs * 8948UL) >> 12;     // steps/s * 65536 / 30000 (8948/4096 = 2.18457)
  if (r > 65535UL) r = 65535UL;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { a_rate[i] = (uint16_t)r; }
}

static void stop_all_now() {
  for (uint8_t i = 0; i < N_STEPPERS; i++) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { a_rate[i] = 0; }
    set_target(i, pos_now(i));
    p_v[i] = 0;
  }
  moving_mask = 0;
}

static void plan_axis(uint8_t i) {
  reload(i);                                         // refill the ISR step budget (moves > 65535 steps)
  int32_t pos = pos_now(i), tgt = tgt_now(i);
  int32_t r = tgt - pos;
  int32_t v = p_v[i];
  int32_t dv = p_alim[i] * PLAN_MS / 1000; if (dv < 1) dv = 1;
  if (r == 0) {
    p_v[i] = 0; set_rate(i, 0); moving_mask &= ~(1 << i); return;
  }
  int8_t need = r > 0 ? 1 : -1;
  int32_t va = v < 0 ? -v : v;
  if (v != 0 && ((v > 0) != (need > 0))) {          // moving the wrong way: brake first
    va -= dv; if (va < 0) va = 0;
    v = (v > 0) ? va : -va;
  } else {
    int32_t ra = r < 0 ? -r : r;
    int32_t sd = (int32_t)(((uint32_t)va * (uint32_t)va) / (uint32_t)(2 * p_alim[i]));
    sd += va * PLAN_MS / 1000 + 1;                    // one period of look-ahead
    if (ra <= sd) { va -= dv; if (va < p_vmin[i]) va = p_vmin[i]; }
    else if (va < p_vlim[i]) { va += dv; if (va > p_vlim[i]) va = p_vlim[i]; }
    else if (va > p_vlim[i]) { va -= dv; if (va < p_vlim[i]) va = p_vlim[i]; }
    if (va < p_vmin[i]) va = p_vmin[i];
    if (v == 0) set_dir_pin(i, need);                 // rate is 0 here, safe to change DIR
    v = need * va;
  }
  p_v[i] = v;
  set_rate(i, v < 0 ? -v : v);
  moving_mask |= (1 << i);
}

// ------------------------------------------------------------------ encoders
static uint16_t enc_raw[N_STEPPERS];
static uint8_t enc_status[N_STEPPERS];
static uint8_t enc_err_count[N_STEPPERS];
static uint8_t enc_jump_count[N_STEPPERS];
static bool enc_valid[N_STEPPERS];
static uint32_t enc_t_ms[N_STEPPERS];
static uint8_t enc_next = 0;
static uint8_t enc_cycle = 0;
static bool enc_enabled = true;     // FM_SELFTEST turns this off (no I2C devices in the simulator)

static bool mux_select(uint8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write((uint8_t)(1 << ch));
  return Wire.endTransmission() == 0;
}
static bool as5600_read(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(ENC_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)ENC_ADDR, n) != n) return false;
  for (uint8_t k = 0; k < n; k++) buf[k] = Wire.read();
  return true;
}
static float wrap_deg(int16_t counts) { return counts * (360.0f / 4096.0f); }
static float enc_deg(uint8_t i) {
  int16_t d = (int16_t)((enc_raw[i] - cal.zero[i]) & 0x0FFF);
  if (d >= 2048) d -= 4096;
  return cal.esign[i] * wrap_deg(d);
}
static float step_deg(uint8_t i) { return pos_now(i) / JC_STEPS_PER_DEG[i]; }

static void fault(uint16_t f, uint8_t joint_mask) {
  g_faults |= f; g_fault_joints |= joint_mask;
  if (f & FAULT_LATCHING) {
    stop_all_now();                       // drivers stay enabled (holding) unless power is gone
    if (g_state == ST_ENABLED || g_state == ST_DIAG) g_state = ST_FAULT;
  }
}

static void enc_poll_one() {
  if (!enc_enabled) return;
  uint8_t i = enc_next; enc_next = (enc_next + 1) % N_STEPPERS;
  uint8_t b[2];
  bool ok = mux_select(i) && as5600_read(0x0C, b, 2);          // RAW ANGLE 0x0C/0x0D
  if (ok && (enc_cycle % 10) == 0) ok = as5600_read(0x0B, &enc_status[i], 1);   // STATUS 0x0B: MD = bit5 (0x20), ML = bit4 (0x10), MH = bit3 (0x08) per AS5600 datasheet
  if (i == N_STEPPERS - 1) enc_cycle++;
  if (!ok) {
    if (++enc_err_count[i] >= 3) { enc_valid[i] = false; if (g_state == ST_ENABLED) fault(F_ENC_COMM, 1 << i); }
    return;
  }
  enc_err_count[i] = 0;
  uint16_t raw = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];
  uint32_t now = millis();
  bool mag_ok = (enc_status[i] & 0x20) && !(enc_status[i] & 0x18);
  if (!mag_ok && enc_cycle > 1) { enc_valid[i] = false; if (g_state == ST_ENABLED) fault(F_ENC_MAGNET, 1 << i); }
  if (enc_valid[i]) {
    int16_t d = (int16_t)((raw - enc_raw[i]) & 0x0FFF); if (d >= 2048) d -= 4096;
    float jump = fabs(wrap_deg(d));
    float allowed = JC_VMAX_DEG_S[i] * 3.0f * (now - enc_t_ms[i]) / 1000.0f + 2.0f;
    if (jump > allowed) {
      if (++enc_jump_count[i] >= 2 && g_state == ST_ENABLED) fault(F_ENC_JUMP, 1 << i);
      return;                                  // ignore this sample
    }
    enc_jump_count[i] = 0;
  }
  enc_raw[i] = raw; enc_t_ms[i] = now;
  if (mag_ok || enc_cycle <= 1) enc_valid[i] = true;
}

static bool all_enc_valid() { for (uint8_t i = 0; i < N_STEPPERS; i++) if (!enc_valid[i]) return false; return true; }

// closed loop at the joint output: following error while moving, re-sync at rest
static uint8_t corr_count[N_STEPPERS];
static uint32_t rest_since[N_STEPPERS];
static void enc_supervise() {
  if (g_state != ST_ENABLED || !enc_enabled) return;
  uint32_t now = millis();
  for (uint8_t i = 0; i < N_STEPPERS; i++) {
    if (!enc_valid[i]) continue;
    float err = enc_deg(i) - step_deg(i);
    if (fabs(err) > JC_FOLLOW_ERR_DEG[i]) { fault(F_FOLLOW, 1 << i); return; }
    if (moving_mask & (1 << i)) { rest_since[i] = now; continue; }
    if (now - rest_since[i] > 150 && corr_count[i] < 3 && fabs(err) > 2.0f * 360.0f / 4096.0f) {
      int32_t p = lround(enc_deg(i) * JC_STEPS_PER_DEG[i]);
      set_pos(i, p);                                           // target unchanged -> planner corrects
      corr_count[i]++; rest_since[i] = now;
    }
  }
}

// ------------------------------------------------------------------ limits, motor power
static uint8_t lim_state = 0, lim_cnt[3];
static bool force_lim_ok = false;     // FM_SELFTEST only (simulator pins float high)
static uint8_t lim_override = 0;      // limit loops already open when ENABLE / DIAG,ON was accepted (recovery)
static float vmot_v = 0;
static void read_limits() {
  for (uint8_t k = 0; k < 3; k++) {
    bool open_ = digitalRead(PIN_LIM[k]) == HIGH;          // NC loop to GND: HIGH = tripped or broken
    if (force_lim_ok) open_ = false;
    if (open_) { if (lim_cnt[k] < 3) lim_cnt[k]++; } else lim_cnt[k] = 0;
    if (lim_cnt[k] >= 3) lim_state |= (1 << k); else lim_state &= ~(1 << k);
  }
  lim_override &= lim_state;                                // switch closed again -> normal checking
  uint8_t bad = lim_state & ~lim_override;
  if (bad && (g_state == ST_ENABLED || g_state == ST_DIAG)) fault(F_LIMIT, bad);
}
static bool force_vmot_ok = false;   // FM_SELFTEST only
static void read_vmot() {
  vmot_v = analogRead(PIN_VMOT) * (5.0f / 1023.0f) * VMOT_DIV;
  if (force_vmot_ok) vmot_v = 24.0f;
  if ((g_state == ST_ENABLED || g_state == ST_DIAG || g_state == ST_FAULT) && vmot_v < VMOT_LOST_V) enter_estop();
}

static void drivers_enable(bool on) {
  digitalWrite(PIN_EN_SHIELD, on ? LOW : HIGH);
  digitalWrite(PIN_EN_J5, on ? LOW : HIGH);
}

// ------------------------------------------------------------------ servos (Timer5, 0.5 us ticks, 20 ms frame)
static float j6_cmd = 0, j6_now = 0; static bool j6_on = false;
static float grip_cmd = JC_GRIP_MAX_MM; static bool grip_on = false;
static void servo_init() {
  pinMode(PIN_SERVO_J6, OUTPUT); pinMode(PIN_SERVO_GRIP, OUTPUT);
  digitalWrite(PIN_SERVO_J6, LOW); digitalWrite(PIN_SERVO_GRIP, LOW);
  TCCR5A = _BV(WGM51); TCCR5B = _BV(WGM53) | _BV(WGM52) | _BV(CS51); ICR5 = 39999;
}
static void servo_out(bool j6, bool grip) {
  uint8_t a = _BV(WGM51);
  if (j6) a |= _BV(COM5C1);
  if (grip) a |= _BV(COM5B1);
  TCCR5A = a;
}
static uint16_t j6_us(float deg) { return (uint16_t)(cal.j6_center_us + deg * cal.j6_us_per_deg_x100 / 100.0f); }
static uint16_t grip_us(float mm) {
  float f = (mm - JC_GRIP_MIN_MM) / (JC_GRIP_MAX_MM - JC_GRIP_MIN_MM);
  return (uint16_t)(cal.grip_closed_us + f * ((int16_t)cal.grip_open_us - (int16_t)cal.grip_closed_us));
}
static void servo_update() {
  bool live = (g_state == ST_ENABLED);
  if (!live) { servo_out(false, false); return; }
  float step = JC_J6_VMAX_DEG_S * PLAN_MS / 1000.0f;
  if (j6_now < j6_cmd) j6_now = min(j6_now + step, j6_cmd); else if (j6_now > j6_cmd) j6_now = max(j6_now - step, j6_cmd);
  OCR5C = j6_us(j6_now) * 2;
  OCR5B = grip_us(grip_cmd) * 2;
  servo_out(j6_on, grip_on);
}

// ------------------------------------------------------------------ state transitions
static void enter_estop() {
  drivers_enable(false);
  stop_all_now();
  servo_out(false, false);
  g_faults |= F_ESTOP;
  g_state = ST_ESTOP;
}
static void sync_from_encoders() {
  for (uint8_t i = 0; i < N_STEPPERS; i++) {
    int32_t p = enc_enabled ? lround(enc_deg(i) * JC_STEPS_PER_DEG[i]) : pos_now(i);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { a_rate[i] = 0; }
    a_tgt[i] = p; set_pos(i, p);
    p_v[i] = 0; corr_count[i] = 0; rest_since[i] = millis();
  }
  moving_mask = 0;
}

// ------------------------------------------------------------------ command handling
static char rx_usb[128], rx_link[128];
static uint8_t n_usb = 0, n_link = 0;
static char out[240];
static uint16_t outn;
static uint32_t last_host_ms = 0;

static void out_begin(const char *seq) { outn = 0; out[outn++] = '#'; out[outn++] = 'A'; out[outn++] = ','; out_str(seq); out[outn++] = ','; }
static void out_str(const char *s) { while (*s && outn < sizeof(out) - 8) out[outn++] = *s++; }
static void out_int(long v) { char b[12]; ltoa(v, b, 10); out_str(b); }
static void out_hex(uint16_t v) { char b[8]; utoa(v, b, 16); out_str(b); }
static void out_flt(float v, uint8_t d) { char b[16]; dtostrf(v, 0, d, b); out_str(b); }
static void out_send(Stream &s) { outn = fm_finish_frame(out, outn, sizeof(out)); if (outn) s.write((const uint8_t *)out, outn); }

static int8_t joint_index(const char *s) {
  if (!s || s[0] != 'J' || s[1] < '1' || s[1] > '6' || s[2]) return -1;
  return s[1] - '1';
}
static bool parse_f(const char *s, float *v) { if (!s || !*s) return false; char *e; *v = strtod(s, &e); return *e == 0; }

static void set_move(uint8_t i, float deg, float speed_frac, float time_s) {
  // time_s > 0: stretch the profile so this axis takes time_s (coordinated moves)
  int32_t tgt = lround(deg * JC_STEPS_PER_DEG[i]);
  float vmax = JC_VMAX_DEG_S[i] * JC_STEPS_PER_DEG[i] * speed_frac;
  float amax = JC_ACCEL_DEG_S2[i] * JC_STEPS_PER_DEG[i] * speed_frac * speed_frac;
  if (time_s > 0) {
    float d = fabs((float)(tgt - pos_now(i)));
    float t = (d > vmax * vmax / amax) ? d / vmax + vmax / amax : 2.0f * sqrt(d / amax);
    if (t > 0 && t < time_s) { float s = t / time_s; vmax *= s; amax *= s * s; }
  }
  p_vlim[i] = (int32_t)vmax; if (p_vlim[i] < 20) p_vlim[i] = 20;
  p_alim[i] = (int32_t)amax; if (p_alim[i] < 50) p_alim[i] = 50;
  p_vmin[i] = p_vlim[i] / 50; if (p_vmin[i] < 10) p_vmin[i] = 10;
  corr_count[i] = 0;
  set_target(i, tgt);
  moving_mask |= (1 << i);
}
static float move_time(uint8_t i, float deg, float sf) {
  float d = fabs(deg * JC_STEPS_PER_DEG[i] - pos_now(i));
  float vmax = JC_VMAX_DEG_S[i] * JC_STEPS_PER_DEG[i] * sf, amax = JC_ACCEL_DEG_S2[i] * JC_STEPS_PER_DEG[i] * sf * sf;
  return (d > vmax * vmax / amax) ? d / vmax + vmax / amax : 2.0f * sqrt(d / amax);
}
static bool in_limits(uint8_t i, float deg) { return deg >= JC_LOWER_DEG[i] - 1e-3f && deg <= JC_UPPER_DEG[i] + 1e-3f; }
static bool recover_ok(uint8_t i, float deg) {   // joint on an open limit switch: only moves toward zero
  if (i >= 3 || !(lim_override & (1 << i))) return true;
  float p = step_deg(i);
  return p > 0 ? deg < p : deg > p;
}

#define ERR(code) do { out_str("ERR," code); return; } while (0)

static void cmd_status() {
  out_str("OK,st="); out_str(STATE_NAME[g_state]);
  out_str(",f="); out_hex(g_faults); out_str(",fj="); out_hex(g_fault_joints);
  out_str(",vm="); out_flt(vmot_v, 1);
  out_str(",lim="); out_int(lim_state);
  out_str(",mv="); out_hex(moving_mask);
  out_str(",pos=");
  for (uint8_t i = 0; i < N_STEPPERS; i++) { if (i) out_str(";"); out_flt(step_deg(i), 2); }
  out_str(",enc=");
  for (uint8_t i = 0; i < N_STEPPERS; i++) { if (i) out_str(";"); if (enc_valid[i]) out_flt(enc_deg(i), 2); else out_str("nan"); }
  out_str(",j6="); if (j6_on) out_flt(j6_now, 1); else out_str("off");
  out_str(",grip="); if (grip_on) out_flt(grip_cmd, 1); else out_str("off");
  out_str(",cal="); out_int(cal.calibrated);
}

static void handle(char *payload, Stream &port) {
  // payload: A,<seq>,<CMD>,args...
  char *save = 0;
  char *addr = strtok_r(payload, ",", &save);
  char *seq = strtok_r(0, ",", &save);
  char *cmd = strtok_r(0, ",", &save);
  if (!addr || addr[0] != 'A' || addr[1] || !seq || !cmd) return;     // not for us
  char *a[8]; uint8_t na = 0;
  while (na < 8 && (a[na] = strtok_r(0, ",", &save))) na++;
  last_host_ms = millis();
  out_begin(seq);
  do_cmd(cmd, a, na);
  out_send(port);
}

static void do_cmd(const char *cmd, char **a, uint8_t na) {
  if (!strcmp(cmd, "PING")) { out_str("OK,fw=" FW_VERSION ",proto="); out_int(PROTO_VERSION); return; }
  if (!strcmp(cmd, "STATUS")) { cmd_status(); return; }
  if (!strcmp(cmd, "ESTOP")) { enter_estop(); out_str("OK"); return; }
  if (!strcmp(cmd, "STOP")) {
    for (uint8_t i = 0; i < N_STEPPERS; i++) {     // decelerate: new target = stopping point
      int32_t va = p_v[i] < 0 ? -p_v[i] : p_v[i];
      int32_t sd = (int32_t)(((uint32_t)va * va) / (uint32_t)(2 * max(p_alim[i], 1L)));
      set_target(i, pos_now(i) + (p_v[i] >= 0 ? sd : -sd));
    }
    out_str("OK"); return;
  }
  if (!strcmp(cmd, "DISABLE")) {
    drivers_enable(false); stop_all_now(); servo_out(false, false);
    if (g_state == ST_ENABLED || g_state == ST_DIAG) g_state = ST_DISABLED;
    out_str("OK"); return;
  }
  if (!strcmp(cmd, "RESET")) {
    if (vmot_v < VMOT_OK_V) ERR("VMOT_LOW");
    g_faults &= ~(FAULT_LATCHING | F_HOST_TIMEOUT | F_VMOT_LOW); g_fault_joints = 0;
    for (uint8_t i = 0; i < N_STEPPERS; i++) { enc_err_count[i] = 0; enc_jump_count[i] = 0; }
    drivers_enable(false); stop_all_now();
    g_state = ST_DISABLED; out_str("OK"); return;
  }
  if (!strcmp(cmd, "ENABLE")) {
    if (g_state == ST_ENABLED) { out_str("OK"); return; }
    if (g_state != ST_DISABLED) ERR("NOT_DISABLED");
    if (vmot_v < VMOT_OK_V) { g_faults |= F_VMOT_LOW; ERR("VMOT_LOW"); }
    if (!cal.calibrated) ERR("NOT_CALIBRATED");
    if (enc_enabled && !all_enc_valid()) ERR("ENCODER");
    if (lim_state && !enc_enabled) ERR("LIMIT_ACTIVE");
    sync_from_encoders();                // absolute encoders: no homing move needed
    // Recovery after over-travel: a joint outside its soft limits, or sitting on its open limit switch,
    // may only be moved back toward zero (every MOVE target must be inside the limits anyway).
    lim_override = lim_state;
    uint8_t rec = lim_state;
    for (uint8_t i = 0; i < N_STEPPERS; i++) if (!in_limits(i, step_deg(i))) rec |= (1 << i);
    drivers_enable(true);
    g_state = ST_ENABLED; out_str("OK");
    if (rec) { out_str(",recover="); out_hex(rec); }
    return;
  }
  if (!strcmp(cmd, "MOVE") || !strcmp(cmd, "JOG")) {
    if (g_state != ST_ENABLED) ERR("NOT_ENABLED");
    int8_t i = na > 0 ? joint_index(a[0]) : -1;
    float v, sp = 100;
    if (i < 0 || i > 4 || na < 2 || !parse_f(a[1], &v)) ERR("ARGS");
    if (na > 2 && (!parse_f(a[2], &sp) || sp <= 0 || sp > 100)) ERR("SPEED");
    float deg = !strcmp(cmd, "JOG") ? (tgt_now(i) / JC_STEPS_PER_DEG[i] + v) : v;
    if (!in_limits(i, deg) || !recover_ok(i, deg)) ERR("LIMIT");
    set_move(i, deg, sp / 100.0f, 0); out_str("OK"); return;
  }
  if (!strcmp(cmd, "MOVEJ")) {
    if (g_state != ST_ENABLED) ERR("NOT_ENABLED");
    if (na < 5) ERR("ARGS");
    float d[N_STEPPERS], sp = 100; bool use[N_STEPPERS];
    for (uint8_t i = 0; i < N_STEPPERS; i++) {
      use[i] = strcmp(a[i], "-") != 0;
      if (use[i] && !parse_f(a[i], &d[i])) ERR("ARGS");
      if (use[i] && (!in_limits(i, d[i]) || !recover_ok(i, d[i]))) { out_str("ERR,LIMIT,J"); out_int(i + 1); return; }
    }
    if (na > 5 && (!parse_f(a[5], &sp) || sp <= 0 || sp > 100)) ERR("SPEED");
    float T = 0;
    for (uint8_t i = 0; i < N_STEPPERS; i++) if (use[i]) T = max(T, move_time(i, d[i], sp / 100.0f));
    for (uint8_t i = 0; i < N_STEPPERS; i++) if (use[i]) set_move(i, d[i], sp / 100.0f, T);
    out_str("OK,t="); out_flt(T, 2); return;
  }
  if (!strcmp(cmd, "SERVO")) {
    if (g_state != ST_ENABLED) ERR("NOT_ENABLED");
    float v; if (na < 1 || !parse_f(a[0], &v)) ERR("ARGS");
    if (v < JC_J6_LOWER_DEG || v > JC_J6_UPPER_DEG) ERR("LIMIT");
    if (!j6_on) j6_now = v;    // first command after enable: no ramp source known, go directly
    j6_cmd = v; j6_on = true; out_str("OK"); return;
  }
  if (!strcmp(cmd, "GRIP")) {
    if (g_state != ST_ENABLED) ERR("NOT_ENABLED");
    float v; if (na < 1 || !parse_f(a[0], &v)) ERR("ARGS");
    if (v < JC_GRIP_MIN_MM || v > JC_GRIP_MAX_MM) ERR("LIMIT");
    grip_cmd = v; grip_on = true; out_str("OK"); return;
  }
  if (!strcmp(cmd, "SERVOOFF")) { j6_on = false; grip_on = false; servo_out(false, false); out_str("OK"); return; }
  if (!strcmp(cmd, "LIMITS")) { out_str("OK,lim="); out_int(lim_state); return; }
  if (!strcmp(cmd, "ENC")) {
    int8_t i = na > 0 ? joint_index(a[0]) : -1; if (i < 0 || i > 4) ERR("ARGS");
    uint8_t b[2], st = 0, agc = 0; uint8_t m[2] = {0, 0};
    bool ok = mux_select(i) && as5600_read(0x0C, b, 2) && as5600_read(0x0B, &st, 1) && as5600_read(0x1A, &agc, 1) && as5600_read(0x1B, m, 2);
    if (!ok) ERR("I2C");
    uint16_t raw = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];
    out_str("OK,raw="); out_int(raw); out_str(",st="); out_hex(st); out_str(",md="); out_int((st >> 5) & 1);
    out_str(",ml="); out_int((st >> 4) & 1); out_str(",mh="); out_int((st >> 3) & 1);
    out_str(",agc="); out_int(agc); out_str(",mag="); out_int(((uint16_t)(m[0] & 0x0F) << 8) | m[1]);
    return;
  }
  if (!strcmp(cmd, "CAL")) { do_cal(a, na); return; }
  if (!strcmp(cmd, "DIAG")) { do_diag(a, na); return; }
  out_str("ERR,UNKNOWN");
}

static void do_cal(char **a, uint8_t na) {
  if (na < 1) ERR("ARGS");
  if (g_state == ST_ENABLED) ERR("DISABLE_FIRST");
  if (!strcmp(a[0], "GET")) {
    out_str("OK,cal="); out_int(cal.calibrated); out_str(",zero=");
    for (uint8_t i = 0; i < N_STEPPERS; i++) { if (i) out_str(";"); out_int(cal.zero[i]); }
    out_str(",msign="); for (uint8_t i = 0; i < N_STEPPERS; i++) { if (i) out_str(";"); out_int(cal.msign[i]); }
    out_str(",esign="); for (uint8_t i = 0; i < N_STEPPERS; i++) { if (i) out_str(";"); out_int(cal.esign[i]); }
    out_str(",j6="); out_int(cal.j6_center_us); out_str(";"); out_int(cal.j6_us_per_deg_x100);
    out_str(",grip="); out_int(cal.grip_closed_us); out_str(";"); out_int(cal.grip_open_us);
    return;
  }
  if (!strcmp(a[0], "ZERO")) {          // CAL,ZERO,Jn[,raw]  (default: current reading)
    int8_t i = na > 1 ? joint_index(a[1]) : -1; if (i < 0 || i > 4) ERR("ARGS");
    float v;
    if (na > 2) { if (!parse_f(a[2], &v) || v < 0 || v > 4095) ERR("ARGS"); cal.zero[i] = (uint16_t)v; }
    else { if (!enc_valid[i]) ERR("ENCODER"); cal.zero[i] = enc_raw[i]; }
    out_str("OK,zero="); out_int(cal.zero[i]); return;
  }
  if (!strcmp(a[0], "MSIGN") || !strcmp(a[0], "ESIGN")) {
    int8_t i = na > 1 ? joint_index(a[1]) : -1; float v;
    if (i < 0 || i > 4 || na < 3 || !parse_f(a[2], &v) || (v != 1 && v != -1)) ERR("ARGS");
    if (a[0][0] == 'M') cal.msign[i] = (int8_t)v; else cal.esign[i] = (int8_t)v;
    out_str("OK"); return;
  }
  if (!strcmp(a[0], "SERVO")) {         // CAL,SERVO,J6,<center_us>,<us_per_deg_x100> | CAL,SERVO,GRIP,<closed_us>,<open_us>
    float x, y;
    if (na < 4 || !parse_f(a[2], &x) || !parse_f(a[3], &y) || x < 500 || x > 2500 || y < 1 || y > 2500) ERR("ARGS");
    if (!strcmp(a[1], "J6")) { cal.j6_center_us = (uint16_t)x; cal.j6_us_per_deg_x100 = (uint16_t)y; }
    else if (!strcmp(a[1], "GRIP")) { cal.grip_closed_us = (uint16_t)x; cal.grip_open_us = (uint16_t)y; }
    else ERR("ARGS");
    out_str("OK"); return;
  }
  if (!strcmp(a[0], "DONE")) { cal.calibrated = 1; g_faults &= ~F_NOT_CAL; cal_save(); out_str("OK"); return; }
  if (!strcmp(a[0], "SAVE")) { cal_save(); out_str("OK"); return; }
  if (!strcmp(a[0], "CLEAR")) { cal_defaults(); cal_save(); g_faults |= F_NOT_CAL; out_str("OK"); return; }
  out_str("ERR,ARGS");
}

static void do_diag(char **a, uint8_t na) {
  if (na < 1) ERR("ARGS");
  if (!strcmp(a[0], "ISR")) {
    out_str("OK,isr_max_cycles="); out_int(isr_max_cycles); out_str(",budget="); out_int(F_CPU / TICK_HZ);
    isr_max_cycles = 0; return;
  }
  if (!strcmp(a[0], "ON")) {             // motors on WITHOUT encoder checks, for first jogs / direction finding
    if (g_state != ST_DISABLED) ERR("NOT_DISABLED");
    if (vmot_v < VMOT_OK_V) ERR("VMOT_LOW");
    lim_override = lim_state;            // lets you jog off a tripped switch; you choose the direction
    stop_all_now(); drivers_enable(true); g_state = ST_DIAG; out_str("OK"); return;
  }
  if (!strcmp(a[0], "OFF")) {
    drivers_enable(false); stop_all_now(); if (g_state == ST_DIAG) g_state = ST_DISABLED; out_str("OK"); return;
  }
  if (!strcmp(a[0], "JOGRAW")) {         // DIAG,JOGRAW,Jn,<steps>[,<Hz>]  - raw motor steps, ignores calibration
    if (g_state != ST_DIAG) ERR("NOT_DIAG");
    int8_t i = na > 1 ? joint_index(a[1]) : -1; float s, hz = 400;
    if (i < 0 || i > 4 || na < 3 || !parse_f(a[2], &s) || fabs(s) > DIAG_MAX_STEPS) ERR("ARGS");
    if (na > 3 && (!parse_f(a[3], &hz) || hz < 10 || hz > DIAG_MAX_RATE)) ERR("ARGS");
    p_vlim[i] = (int32_t)hz; p_alim[i] = (int32_t)(hz * 4); p_vmin[i] = 10;
    set_target(i, pos_now(i) + (int32_t)s);
    moving_mask |= (1 << i);
    out_str("OK"); return;
  }
  out_str("ERR,ARGS");
}

static void poll_port(Stream &s, char *buf, uint8_t &n) {
  while (s.available()) {
    char c = (char)s.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) {
        buf[n] = 0;
        char *p; uint16_t pl;
        if (fm_check_frame(buf, n, '@', &p, &pl)) handle(p, s);
        // frames with a bad CRC or garbage (e.g. RS-485 turnaround noise) are dropped silently;
        // the host retries after its timeout.
      }
      n = 0;
    } else if (n < 127) buf[n++] = c; else n = 0;
  }
}

// ------------------------------------------------------------------ setup / loop
static uint32_t t_plan = 0, plan_overruns = 0, loop_max_us = 0;

void setup() {
  for (uint8_t i = 0; i < N_STEPPERS; i++) {
    pinMode(PIN_STEP[i], OUTPUT); digitalWrite(PIN_STEP[i], LOW);
    pinMode(PIN_DIR[i], OUTPUT); digitalWrite(PIN_DIR[i], LOW);
    a_dir[i] = 1;
  }
  pinMode(PIN_EN_SHIELD, OUTPUT); pinMode(PIN_EN_J5, OUTPUT); drivers_enable(false);
  for (uint8_t k = 0; k < 3; k++) pinMode(PIN_LIM[k], INPUT_PULLUP);
  Serial.begin(USB_BAUD);
  Serial1.begin(LINK_BAUD);
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(3000, true);
  servo_init();
  cal_load();
  timer1_start();
#ifdef FM_SELFTEST
  selftest_setup();
#endif
  g_state = ST_DISABLED;
  t_plan = millis();
}

void loop() {
  uint32_t t0 = micros();
  poll_port(Serial1, rx_link, n_link);
  poll_port(Serial, rx_usb, n_usb);
  uint32_t now = millis();
  if (now - t_plan >= PLAN_MS) {
    if (now - t_plan > 2 * PLAN_MS) plan_overruns++;
    t_plan = now;
    read_vmot();
    read_limits();
    if (g_state == ST_ENABLED || g_state == ST_DIAG) for (uint8_t i = 0; i < N_STEPPERS; i++) plan_axis(i);
    servo_update();
    enc_poll_one();
    enc_supervise();
    if (g_state == ST_ENABLED && moving_mask && now - last_host_ms > HOST_TIMEOUT_MS) {
      g_faults |= F_HOST_TIMEOUT;
      char *noargs[1]; out_begin("0"); do_cmd("STOP", noargs, 0);   // decelerate, keep holding
    }
  }
  uint32_t dt = micros() - t0; if (dt > loop_max_us) loop_max_us = dt;
#ifdef FM_SELFTEST
  selftest_loop();
#endif
}

#ifdef FM_SELFTEST
// Built only for the simulator test (firmware/tests/run_simavr.sh): no encoders, no motor power sensing.
// Runs every axis at its maximum step rate at the same time and prints ISR / loop timing on Serial.
static uint32_t st_t0;
static int32_t st_start[N_STEPPERS];
static void selftest_setup() {
  enc_enabled = false; force_vmot_ok = true; force_lim_ok = true; cal.calibrated = 1;
  Serial.println(F("SELFTEST start"));
}
static uint8_t st_phase = 0;
static void selftest_loop() {
  if (st_phase < 6) last_host_ms = millis();   // stand-in for a host that keeps polling (no host timeout)
  if (st_phase == 0 && millis() > 20) {
    g_state = ST_DISABLED; read_vmot();
    char *noargs[1]; out_begin("1"); do_cmd("ENABLE", noargs, 0);
    out[outn] = 0; Serial.print(F("SELFTEST enable reply: ")); Serial.println(out);
    for (uint8_t i = 0; i < N_STEPPERS; i++) st_start[i] = pos_now(i);
    // far targets so every axis cruises at vmax for the whole window
    for (uint8_t i = 0; i < N_STEPPERS; i++) set_move(i, JC_UPPER_DEG[i] - 1.0f, 1.0f, 0);
    isr_max_cycles = 0; isr_body_max = 0; loop_max_us = 0; plan_overruns = 0;
    st_t0 = millis(); st_phase = 1;
  } else if (st_phase == 1 && millis() - st_t0 >= 1500) {
    st_phase = 2;
    Serial.print(F("SELFTEST isr_max_cycles=")); Serial.print(isr_max_cycles);
    Serial.print(F(" isr_body_max=")); Serial.print(isr_body_max);
    Serial.print(F(" budget=")); Serial.print(F_CPU / TICK_HZ);
    Serial.print(F(" loop_max_us=")); Serial.print(loop_max_us);
    Serial.print(F(" plan_overruns=")); Serial.println(plan_overruns);
    for (uint8_t i = 0; i < N_STEPPERS; i++) {
      Serial.print(F("SELFTEST J")); Serial.print(i + 1);
      Serial.print(F(" steps=")); Serial.print(pos_now(i) - st_start[i]);
      Serial.print(F(" v_end=")); Serial.print(p_v[i]);
      Serial.print(F(" vmax=")); Serial.println((long)(JC_VMAX_DEG_S[i] * JC_STEPS_PER_DEG[i]));
    }
    // phase 2: reverse every axis to an exact target with a coordinated MOVEJ; it must land exactly
    char *mv[6]; char d5[] = "5.0", d4[] = "4.0", d3[] = "-3.0", d2[] = "2.5", d1[] = "-10";
    mv[0] = d1; mv[1] = d5; mv[2] = d3; mv[3] = d4; mv[4] = d2;
    last_host_ms = millis(); out_begin("2"); do_cmd("MOVEJ", mv, 5); out[outn] = 0;
    Serial.print(F("SELFTEST movej reply: ")); Serial.println(out);
    st_t0 = millis(); st_phase = 3;
  } else if (st_phase == 3 && (moving_mask == 0 || millis() - st_t0 > 15000)) {
    st_phase = 4;
    Serial.print(F("SELFTEST movej_time_ms=")); Serial.print(millis() - st_t0);
    Serial.print(F(" moving_mask=")); Serial.println(moving_mask);
    for (uint8_t i = 0; i < N_STEPPERS; i++) {
      Serial.print(F("SELFTEST J")); Serial.print(i + 1);
      Serial.print(F(" final_pos=")); Serial.print(pos_now(i));
      Serial.print(F(" target=")); Serial.println(a_tgt[i]);
    }
    // phase 3: coordinated MOVEJ from rest back to zero - all axes should finish together, on the planned time
    char z[] = "0"; char *mz[5] = {z, z, z, z, z};
    last_host_ms = millis(); out_begin("3"); do_cmd("MOVEJ", mz, 5); out[outn] = 0;
    Serial.print(F("SELFTEST rest movej reply: ")); Serial.println(out);
    st_t0 = millis(); st_phase = 5;
  } else if (st_phase == 5) {
    last_host_ms = millis();
    static uint32_t t_done[N_STEPPERS];
    for (uint8_t i = 0; i < N_STEPPERS; i++) if ((moving_mask & (1 << i)) == 0 && !t_done[i]) t_done[i] = millis() - st_t0;
    if (moving_mask == 0 || millis() - st_t0 > 15000) {
      st_phase = 6;
      for (uint8_t i = 0; i < N_STEPPERS; i++) {
        Serial.print(F("SELFTEST J")); Serial.print(i + 1); Serial.print(F(" rest_done_ms=")); Serial.print(t_done[i]);
        Serial.print(F(" pos=")); Serial.println(pos_now(i));
      }
      Serial.println(F("SELFTEST done"));
      Serial.flush();
    cli(); SMCR = _BV(SE); __asm__ __volatile__("sleep");   // simavr exits on sleep with interrupts off
    }
  }
}
#endif
