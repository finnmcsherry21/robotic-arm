// FmProto - framing helpers for the FM arm (see release/docs/protocol.md)
// Frame:  <start><addr>,<seq>,<body>*<CRC16 as 4 upper-case hex>\n
//   start = '@' (request, host -> device) or '#' (reply, device -> host)
//   CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xor-out)
//   computed over every byte after the start character up to (not including) '*'.
#pragma once
#include <stdint.h>
#include <string.h>

static inline uint16_t fm_crc16_update(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  return crc;
}

static inline uint16_t fm_crc16(const char *s, uint16_t n) {
  uint16_t c = 0xFFFF;
  for (uint16_t i = 0; i < n; i++) c = fm_crc16_update(c, (uint8_t)s[i]);
  return c;
}

static inline char fm_hex(uint8_t v) { v &= 0xF; return v < 10 ? (char)('0' + v) : (char)('A' + v - 10); }

static inline int8_t fm_unhex(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Check a received line (without the trailing \n / \r). Returns 1 if the start char matches,
// the CRC is present and correct. On success *payload points after the start char and
// *payload_len is the length up to the '*'.
static inline uint8_t fm_check_frame(char *line, uint16_t len, char start, char **payload, uint16_t *payload_len) {
  if (len < 7 || line[0] != start) return 0;
  if (line[len - 5] != '*') return 0;
  uint16_t want = 0;
  for (uint8_t i = 0; i < 4; i++) {
    int8_t h = fm_unhex(line[len - 4 + i]);
    if (h < 0) return 0;
    want = (uint16_t)((want << 4) | (uint8_t)h);
  }
  uint16_t got = fm_crc16(line + 1, len - 6);
  if (got != want) return 0;
  *payload = line + 1;
  *payload_len = len - 6;
  line[len - 5] = '\0';  // terminate payload for strtok-style parsing
  return 1;
}

// Append "*XXXX\n" for the frame in buf (buf[0] is the start char). Returns new length.
static inline uint16_t fm_finish_frame(char *buf, uint16_t len, uint16_t cap) {
  if (len + 7 > cap) return 0;
  uint16_t c = fm_crc16(buf + 1, len - 1);
  buf[len++] = '*';
  buf[len++] = fm_hex(c >> 12);
  buf[len++] = fm_hex(c >> 8);
  buf[len++] = fm_hex(c >> 4);
  buf[len++] = fm_hex(c);
  buf[len++] = '\n';
  buf[len] = '\0';
  return len;
}
