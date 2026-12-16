// NEO-6M GPS receiver (GY-NEO6MV2 style module) for Wokwi
//
// UART output at 9600 baud, 8N1: NMEA 0183 sentences once a second
// (RMC, VTG, GGA, GSA, GSV, GLL), the power-up $GPTXT banner, and a
// 100 ms PPS pulse at each whole second while there is a fix.
//
// UART input: UBX CFG-RATE, CFG-MSG, CFG-PRT (poll), CFG-RST, CFG-CFG and
// other CFG messages, polls of NAV-POSLLH, NAV-STATUS, NAV-VELNED,
// NAV-TIMEUTC and MON-VER, and NMEA $PUBX,40 (set a sentence's rate).
//
// The position, altitude, speed, heading, satellite count and signal come
// from sliders. With a speed set, the position moves along the heading.
//
// Written by Claude (Anthropic) with Darwin WasWrong. Co-author: AnonEngineering,
// who spotted that the PPS LED never lit; Gemini (Google) wrote that fix.
// MIT license.

#include "wokwi-api.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define DISP_W 96
#define DISP_H 80
#define TXQ    4096
#define EARTH_R 6371000.0

// NMEA sentences, in the order a NEO-6 sends them in each epoch
enum { M_RMC, M_VTG, M_GGA, M_GSA, M_GSV, M_GLL, M_ZDA, M_COUNT };
static const uint8_t NMEA_ID[M_COUNT]   = { 0x04, 0x05, 0x00, 0x02, 0x03, 0x01, 0x08 };
static const char   *NMEA_NAME[M_COUNT] = { "RMC", "VTG", "GGA", "GSA", "GSV", "GLL", "ZDA" };
static const uint8_t NMEA_DEFAULT[M_COUNT] = { 1, 1, 1, 1, 1, 1, 0 };

// UBX NAV messages that can be polled or sent each epoch
enum { U_POSLLH, U_STATUS, U_VELNED, U_TIMEUTC, U_COUNT };
static const uint8_t UBX_ID[U_COUNT] = { 0x02, 0x03, 0x12, 0x21 };

// satellites: PRN, elevation, azimuth (the first ones are the strongest)
static const uint16_t SATS[16][3] = {
  { 5, 72, 47}, {13, 61, 268}, {15, 55, 131}, {21, 48, 312}, {29, 40, 189},
  { 2, 34, 71}, {18, 29, 222}, {26, 25, 15},  { 7, 21, 156}, {10, 17, 290},
  {24, 14, 102}, {30, 11, 341}, {16, 8, 245}, {20, 6, 33},  {12, 4, 181},
  {31, 3, 297},
};

typedef struct {
  uart_dev_t uart;
  pin_t pps;
  uint32_t baud;

  uint32_t a_lat, a_lon, a_alt, a_speed, a_heading, a_sats, a_signal, a_noise;
  float last_lat, last_lon;
  double lat, lon;               // true position (deg)
  double n_north, n_east, n_up;  // position noise (m)

  int64_t base_ms;               // UTC at power-up, ms since 1970
  uint64_t t_ms;                 // time of the current epoch since power-up
  uint32_t meas_ms;              // measurement period
  uint32_t ttff_ms;              // cold start time to first fix
  uint32_t epoch;

  bool ever_fixed, time_known, sky;
  uint64_t acq_ms;               // when the satellites came into view
  uint64_t first_fix_ms;
  int fix;                       // 0 none, 2 = 2D, 3 = 3D

  uint8_t nmea_rate[M_COUNT];
  uint8_t ubx_rate[U_COUNT];

  // transmit queue
  uint8_t q[TXQ];
  uint32_t q_head, q_tail;
  uint8_t sending[64];
  bool busy;
  uint32_t dropped;

  // receive parser
  int rx_state;
  uint8_t rx_cls, rx_id;
  uint16_t rx_len, rx_pos;
  uint8_t rx_buf[260];
  uint8_t rx_ck_a;
  char nmea_in[90];
  int nmea_len;
  bool in_nmea;

  timer_t epoch_timer, pps_timer, pps_off_timer, disp_timer, banner_timer;
  bool pps_on;

  uint32_t rng;
  buffer_t fb;
  uint32_t fb_w, fb_h;
  uint8_t pixels[DISP_W * DISP_H * 4];
} chip_t;

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static float frand(chip_t *c) {                      // 0..1
  c->rng = c->rng * 1664525u + 1013904223u;
  return (float)(c->rng >> 8) / 16777216.0f;
}

static float gauss(chip_t *c) {
  float s = 0;
  for (int i = 0; i < 4; i++) s += frand(c);
  return (s - 2.0f) * 1.732f;                        // about unit variance
}

static int64_t days_from_civil(int y, int m, int d) {
  y -= m <= 2;
  int64_t era = (y >= 0 ? y : y - 399) / 400;
  int yoe = (int)(y - era * 400);
  int doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
  int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

static void civil_from_days(int64_t z, int *y, int *m, int *d) {
  z += 719468;
  int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  int doe = (int)(z - era * 146097);
  int yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  int mp = (5 * doy + 2) / 153;
  *d = doy - (153 * mp + 2) / 5 + 1;
  *m = mp < 10 ? mp + 3 : mp - 9;
  *y = (int)(yoe + era * 400) + (*m <= 2);
}

typedef struct { int y, mo, d, h, mi, s, cs; int64_t ms; } utc_t;

static utc_t utc_now(chip_t *c) {
  utc_t u;
  u.ms = c->base_ms + (int64_t)c->t_ms;
  int64_t days = u.ms / 86400000;
  int64_t msd = u.ms % 86400000;
  civil_from_days(days, &u.y, &u.mo, &u.d);
  u.h = (int)(msd / 3600000);
  u.mi = (int)(msd / 60000 % 60);
  u.s = (int)(msd / 1000 % 60);
  u.cs = (int)(msd / 10 % 100);
  return u;
}

static uint32_t gps_itow(chip_t *c) {                  // ms into the GPS week
  int64_t gps_ms = c->base_ms + (int64_t)c->t_ms + 18000   // leap seconds
                   - days_from_civil(1980, 1, 6) * 86400000LL;
  return (uint32_t)(gps_ms % (7 * 86400000LL));
}

// fixed-point number to text, no floating-point printf needed
static int fx(char *out, double v, int dec) {
  long long scale = 1;
  for (int i = 0; i < dec; i++) scale *= 10;
  long long n = llround(fabs(v) * scale);
  const char *sign = (v < 0 && n != 0) ? "-" : "";
  if (dec == 0) return sprintf(out, "%s%lld", sign, n);
  return sprintf(out, "%s%lld.%0*lld", sign, n / scale, dec, n % scale);
}

// ---------------------------------------------------------------------------
// transmit queue
// ---------------------------------------------------------------------------

static void kick(chip_t *c) {
  if (c->busy || c->q_head == c->q_tail) return;
  uint32_t n = 0;
  while (n < sizeof c->sending && c->q_tail != c->q_head) {
    c->sending[n++] = c->q[c->q_tail];
    c->q_tail = (c->q_tail + 1) % TXQ;
  }
  c->busy = true;
  uart_write(c->uart, c->sending, n);
}

static void on_write_done(void *user_data) {
  chip_t *c = user_data;
  c->busy = false;
  kick(c);
}

static void tx(chip_t *c, const uint8_t *data, uint32_t len) {
  uint32_t used = (c->q_head + TXQ - c->q_tail) % TXQ;
  if (used + len >= TXQ - 1) { c->dropped++; return; }   // buffer full: message lost
  for (uint32_t i = 0; i < len; i++) {
    c->q[c->q_head] = data[i];
    c->q_head = (c->q_head + 1) % TXQ;
  }
  kick(c);
}

static void nmea(chip_t *c, const char *body) {      // body starts with '$'
  char s[128];
  uint8_t ck = 0;
  for (const char *p = body + 1; *p; p++) ck ^= (uint8_t)*p;
  int n = snprintf(s, sizeof s, "%s*%02X\r\n", body, ck);
  tx(c, (const uint8_t *)s, (uint32_t)n);
}

static void ubx(chip_t *c, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
  uint8_t m[300];
  m[0] = 0xB5; m[1] = 0x62; m[2] = cls; m[3] = id; m[4] = len & 0xFF; m[5] = len >> 8;
  memcpy(&m[6], payload, len);
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 6 + len; i++) { a += m[i]; b += a; }
  m[6 + len] = a; m[7 + len] = b;
  tx(c, m, 8 + len);
}

static void ack(chip_t *c, uint8_t cls, uint8_t id, bool ok) {
  uint8_t p[2] = { cls, id };
  ubx(c, 0x05, ok ? 0x01 : 0x00, p, 2);
}

static void put_u16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void put_u32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

// ---------------------------------------------------------------------------
// the fix
// ---------------------------------------------------------------------------

static int sats_used(chip_t *c) { return c->fix ? (int)clampf(attr_read_float(c->a_sats), 0, 12) : 0; }
static int sats_in_view(chip_t *c) {
  if (!c->sky) return 0;
  int n = (int)clampf(attr_read_float(c->a_sats), 0, 12);
  return n == 0 ? 0 : (n + 3 > 16 ? 16 : n + 3);
}
static double hdop(chip_t *c) { int n = sats_used(c); return n >= 3 ? 0.6 + 3.6 / n : 99.99; }

static double rep_lat(chip_t *c) { return c->lat + c->n_north / EARTH_R * 180.0 / M_PI; }
static double rep_lon(chip_t *c) {
  return c->lon + c->n_east / (EARTH_R * cos(c->lat * M_PI / 180.0)) * 180.0 / M_PI;
}
static double rep_alt(chip_t *c) { return attr_read_float(c->a_alt) + c->n_up; }
static double speed_kmh(chip_t *c) { return clampf(attr_read_float(c->a_speed), 0, 2000); }
static double heading(chip_t *c) {
  double h = fmod(attr_read_float(c->a_heading), 360.0);
  return h < 0 ? h + 360 : h;
}

static void update_state(chip_t *c) {
  // a moved slider sets a new position
  float la = attr_read_float(c->a_lat), lo = attr_read_float(c->a_lon);
  if (la != c->last_lat || lo != c->last_lon) {
    c->lat = clampf(la, -89.9999f, 89.9999f);
    c->lon = lo;
    c->last_lat = la; c->last_lon = lo;
  }

  // move along the heading
  double dt = c->meas_ms / 1000.0;
  double d = speed_kmh(c) / 3.6 * dt;
  if (d > 0) {
    double h = heading(c) * M_PI / 180.0;
    c->lat += d * cos(h) / EARTH_R * 180.0 / M_PI;
    c->lon += d * sin(h) / (EARTH_R * cos(c->lat * M_PI / 180.0)) * 180.0 / M_PI;
    if (c->lat > 89.9999) c->lat = 89.9999;
    if (c->lat < -89.9999) c->lat = -89.9999;
    if (c->lon > 180) c->lon -= 360;
    if (c->lon < -180) c->lon += 360;
  }

  // noise: a slow random walk, about the slider's value in metres rms
  double nm = clampf(attr_read_float(c->a_noise), 0, 50);
  c->n_north = 0.8 * c->n_north + 0.6 * gauss(c) * nm;
  c->n_east  = 0.8 * c->n_east  + 0.6 * gauss(c) * nm;
  c->n_up    = 0.8 * c->n_up    + 0.9 * gauss(c) * nm;

  // satellites and fix
  bool sky = attr_read_float(c->a_signal) >= 0.5f && attr_read_float(c->a_sats) >= 2.5f;
  if (sky && !c->sky) c->acq_ms = c->t_ms;
  c->sky = sky;
  uint32_t need = c->ever_fixed ? 1000 : c->ttff_ms;
  if (sky && c->t_ms - c->acq_ms >= need) {
    if (!c->ever_fixed) {
      c->ever_fixed = true;
      c->first_fix_ms = c->t_ms;
      printf("NEO-6M: first fix after %u.%u s\n", (unsigned)(c->t_ms / 1000), (unsigned)(c->t_ms % 1000 / 100));
    }
    c->time_known = true;
    c->fix = attr_read_float(c->a_sats) >= 3.5f ? 3 : 2;
  } else {
    c->fix = 0;
  }
}

// ---------------------------------------------------------------------------
// NMEA sentences
// ---------------------------------------------------------------------------

static void fmt_lat(char *o, double v) {
  long long t = llround(fabs(v) * 60 * 100000);
  sprintf(o, "%02lld%02lld.%05lld,%c", t / 6000000, t % 6000000 / 100000, t % 100000, v < 0 ? 'S' : 'N');
}
static void fmt_lon(char *o, double v) {
  long long t = llround(fabs(v) * 60 * 100000);
  sprintf(o, "%03lld%02lld.%05lld,%c", t / 6000000, t % 6000000 / 100000, t % 100000, v < 0 ? 'W' : 'E');
}

static void send_nmea(chip_t *c, int m) {
  char b[128], t[16] = "", dt[8] = "", la[20] = ",", lo[20] = ",", x[24], y[24], z[24];
  utc_t u = utc_now(c);
  if (c->time_known) {
    sprintf(t, "%02d%02d%02d.%02d", u.h, u.mi, u.s, u.cs);
    sprintf(dt, "%02d%02d%02d", u.d, u.mo, u.y % 100);
  }
  if (c->fix) { fmt_lat(la, rep_lat(c)); fmt_lon(lo, rep_lon(c)); }
  double kmh = speed_kmh(c);

  switch (m) {
  case M_RMC:
    if (c->fix) { fx(x, kmh / 1.852, 3); fx(y, heading(c), 2); } else { x[0] = y[0] = 0; }
    snprintf(b, sizeof b, "$GPRMC,%s,%c,%s,%s,%s,%s,%s,,,%c", t, c->fix ? 'A' : 'V', la, lo, x, y, dt,
             c->fix ? 'A' : 'N');
    break;
  case M_VTG:
    if (c->fix) {
      fx(x, heading(c), 2); fx(y, kmh / 1.852, 3); fx(z, kmh, 3);
      snprintf(b, sizeof b, "$GPVTG,%s,T,,M,%s,N,%s,K,A", x, y, z);
    } else {
      snprintf(b, sizeof b, "$GPVTG,,,,,,,,,N");
    }
    break;
  case M_GGA:
    if (c->fix) {
      fx(x, hdop(c), 2); fx(y, rep_alt(c), 1);
      snprintf(b, sizeof b, "$GPGGA,%s,%s,%s,1,%02d,%s,%s,M,0.0,M,,", t, la, lo, sats_used(c), x, y);
    } else {
      snprintf(b, sizeof b, "$GPGGA,%s,,,,,0,%02d,99.99,,,,,,", t, 0);
    }
    break;
  case M_GSA: {
    int n = sats_used(c), k = sprintf(b, "$GPGSA,A,%d", c->fix ? c->fix : 1);
    for (int i = 0; i < 12; i++) {
      if (i < n) k += sprintf(b + k, ",%02d", SATS[i][0]);
      else k += sprintf(b + k, ",");
    }
    if (c->fix) {
      double h = hdop(c);
      fx(x, h * 1.7, 2); fx(y, h, 2); fx(z, c->fix == 3 ? h * 1.4 : 99.99, 2);
      sprintf(b + k, ",%s,%s,%s", x, y, z);
    } else {
      sprintf(b + k, ",99.99,99.99,99.99");
    }
    break;
  }
  case M_GSV: {
    int n = sats_in_view(c), used = sats_used(c);
    int msgs = n == 0 ? 1 : (n + 3) / 4;
    for (int i = 0; i < msgs; i++) {
      int k = sprintf(b, "$GPGSV,%d,%d,%02d", msgs, i + 1, n);
      for (int j = i * 4; j < n && j < i * 4 + 4; j++) {
        int snr = j < used ? 30 + (SATS[j][0] * 7) % 16 : (c->sky && j < n - 3 ? 22 : 12 + SATS[j][0] % 6);
        k += sprintf(b + k, ",%02d,%02d,%03d,%02d", SATS[j][0], SATS[j][1], SATS[j][2], snr);
      }
      nmea(c, b);
    }
    return;
  }
  case M_GLL:
    snprintf(b, sizeof b, "$GPGLL,%s,%s,%s,%c,%c", la, lo, t, c->fix ? 'A' : 'V', c->fix ? 'A' : 'N');
    break;
  case M_ZDA:
    if (c->time_known) snprintf(b, sizeof b, "$GPZDA,%s,%02d,%02d,%04d,00,00", t, u.d, u.mo, u.y);
    else snprintf(b, sizeof b, "$GPZDA,,,,,00,00");
    break;
  default:
    return;
  }
  nmea(c, b);
}

// ---------------------------------------------------------------------------
// UBX messages
// ---------------------------------------------------------------------------

static void send_ubx_nav(chip_t *c, int m) {
  uint8_t p[40];
  memset(p, 0, sizeof p);
  uint32_t itow = gps_itow(c);
  put_u32(p, itow);
  switch (m) {
  case U_POSLLH: {
    if (c->fix) {
      put_u32(p + 4, (uint32_t)(int32_t)llround(rep_lon(c) * 1e7));
      put_u32(p + 8, (uint32_t)(int32_t)llround(rep_lat(c) * 1e7));
      put_u32(p + 12, (uint32_t)(int32_t)llround(rep_alt(c) * 1000));   // geoid separation 0
      put_u32(p + 16, (uint32_t)(int32_t)llround(rep_alt(c) * 1000));
      put_u32(p + 20, (uint32_t)llround(hdop(c) * 2500));
      put_u32(p + 24, (uint32_t)llround(hdop(c) * 4000));
    } else {
      put_u32(p + 20, 0xFFFFFFFF); put_u32(p + 24, 0xFFFFFFFF);
    }
    ubx(c, 0x01, 0x02, p, 28);
    break;
  }
  case U_STATUS:
    p[4] = (uint8_t)c->fix;
    p[5] = (c->fix ? 0x01 : 0) | (c->time_known ? 0x0C : 0);
    put_u32(p + 8, c->ever_fixed ? (uint32_t)c->first_fix_ms : 0);
    put_u32(p + 12, (uint32_t)c->t_ms);
    ubx(c, 0x01, 0x03, p, 16);
    break;
  case U_VELNED: {
    double v = c->fix ? speed_kmh(c) / 3.6 : 0, h = heading(c) * M_PI / 180;
    put_u32(p + 4, (uint32_t)(int32_t)llround(v * cos(h) * 100));
    put_u32(p + 8, (uint32_t)(int32_t)llround(v * sin(h) * 100));
    put_u32(p + 16, (uint32_t)llround(v * 100));
    put_u32(p + 20, (uint32_t)llround(v * 100));
    put_u32(p + 24, (uint32_t)(int32_t)llround(heading(c) * 1e5));
    put_u32(p + 28, c->fix ? 50 : 2000);
    put_u32(p + 32, c->fix ? 100000 : 18000000);
    ubx(c, 0x01, 0x12, p, 36);
    break;
  }
  case U_TIMEUTC: {
    utc_t u = utc_now(c);
    put_u32(p + 4, c->time_known ? 30 : 0xFFFFFFFF);
    put_u32(p + 8, (uint32_t)(int32_t)((u.ms % 1000) * 1000000));
    put_u16(p + 12, (uint16_t)u.y);
    p[14] = u.mo; p[15] = u.d; p[16] = u.h; p[17] = u.mi; p[18] = u.s;
    p[19] = c->time_known ? 0x07 : 0x00;
    ubx(c, 0x01, 0x21, p, 20);
    break;
  }
  }
}

static void send_mon_ver(chip_t *c) {
  uint8_t p[100];
  memset(p, 0, sizeof p);
  strcpy((char *)p, "7.03 (45969)");
  strcpy((char *)p + 30, "00040007");
  strcpy((char *)p + 40, "EMULATED IN WOKWI");
  ubx(c, 0x0A, 0x04, p, 70);
}

static void banner(chip_t *c) {
  nmea(c, "$GPTXT,01,01,02,u-blox ag - www.u-blox.com");
  nmea(c, "$GPTXT,01,01,02,HW  UBX-G60xx  00040007 FF7FFFFFp");
  nmea(c, "$GPTXT,01,01,02,ROM CORE 7.03 (45969) Mar 17 2011 16:18:34");
  nmea(c, "$GPTXT,01,01,02,ANTSTATUS=OK");
}

// ---------------------------------------------------------------------------
// epochs and PPS
// ---------------------------------------------------------------------------

static void on_banner(void *user_data) { banner(user_data); }

static void on_epoch(void *user_data) {
  chip_t *c = user_data;
  c->t_ms += c->meas_ms;
  c->epoch++;
  update_state(c);
  for (int m = 0; m < M_COUNT; m++)
    if (c->nmea_rate[m] && c->epoch % c->nmea_rate[m] == 0) send_nmea(c, m);
  for (int m = 0; m < U_COUNT; m++)
    if (c->ubx_rate[m] && c->epoch % c->ubx_rate[m] == 0) send_ubx_nav(c, m);
}

static void draw(chip_t *c);

// The pulse is as long as the display refresh period, so the LED is redrawn
// at each edge instead of waiting for the next refresh.
static void on_pps(void *user_data) {
  chip_t *c = user_data;
  if (!c->fix) return;
  pin_write(c->pps, HIGH);
  c->pps_on = true;
  draw(c);                                         // LED on
  timer_start(c->pps_off_timer, 100000, false);
}

static void on_pps_off(void *user_data) {
  chip_t *c = user_data;
  pin_write(c->pps, LOW);
  c->pps_on = false;
  draw(c);                                         // LED off
}

static void set_rate(chip_t *c, uint32_t ms) {
  c->meas_ms = ms;
  timer_stop(c->epoch_timer);
  timer_start(c->epoch_timer, ms * 1000, true);
  printf("NEO-6M: measurement period %u ms\n", (unsigned)ms);
}

static void defaults(chip_t *c) {
  memcpy(c->nmea_rate, NMEA_DEFAULT, sizeof c->nmea_rate);
  memset(c->ubx_rate, 0, sizeof c->ubx_rate);
}

// ---------------------------------------------------------------------------
// input: UBX and NMEA
// ---------------------------------------------------------------------------

static int find_msg(uint8_t cls, uint8_t id, bool *is_nmea) {
  if (cls == 0xF0) {
    for (int m = 0; m < M_COUNT; m++) if (NMEA_ID[m] == id) { *is_nmea = true; return m; }
  } else if (cls == 0x01) {
    for (int m = 0; m < U_COUNT; m++) if (UBX_ID[m] == id) { *is_nmea = false; return m; }
  }
  return -1;
}

static void handle_ubx(chip_t *c, uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len) {
  if (cls == 0x06) {
    switch (id) {
    case 0x08:                                     // CFG-RATE
      if (len == 0) {
        uint8_t r[6];
        put_u16(r, (uint16_t)c->meas_ms); put_u16(r + 2, 1); put_u16(r + 4, 1);
        ubx(c, 0x06, 0x08, r, 6);
        ack(c, 0x06, 0x08, true);
      } else if (len == 6) {
        uint16_t ms = p[0] | p[1] << 8;
        if (ms < 100) { ack(c, 0x06, 0x08, false); return; }
        ack(c, 0x06, 0x08, true);
        set_rate(c, ms);
      } else ack(c, 0x06, 0x08, false);
      return;
    case 0x01: {                                   // CFG-MSG
      bool is_nmea = false;
      int m = len >= 2 ? find_msg(p[0], p[1], &is_nmea) : -1;
      if (m < 0) { ack(c, 0x06, 0x01, false); return; }
      uint8_t *rate = is_nmea ? &c->nmea_rate[m] : &c->ubx_rate[m];
      if (len == 2) {
        uint8_t r[8] = { p[0], p[1], 0, *rate, 0, 0, 0, 0 };
        ubx(c, 0x06, 0x01, r, 8);
        ack(c, 0x06, 0x01, true);
        return;
      }
      if (len == 3) *rate = p[2];
      else if (len == 8) *rate = p[3];             // UART1
      else { ack(c, 0x06, 0x01, false); return; }
      ack(c, 0x06, 0x01, true);
      if (is_nmea) printf("NEO-6M: GP%s every %u epoch(s)\n", NMEA_NAME[m], *rate);
      else printf("NEO-6M: UBX NAV 0x%02X every %u epoch(s)\n", UBX_ID[m], *rate);
      return;
    }
    case 0x00:                                     // CFG-PRT
      if (len <= 1) {
        uint8_t r[20] = { 1 };
        put_u16(r + 4, 0x08D0); put_u32(r + 8, c->baud);
        put_u16(r + 12, 0x0007); put_u16(r + 14, 0x0003);
        ubx(c, 0x06, 0x00, r, 20);
        ack(c, 0x06, 0x00, true);
      } else if (len == 20 && p[0] == 1) {
        uint32_t baud = p[8] | p[9] << 8 | p[10] << 16 | (uint32_t)p[11] << 24;
        if (baud != c->baud) printf("NEO-6M: baud change to %u not emulated; set the baud attribute\n", (unsigned)baud);
        ack(c, 0x06, 0x00, baud == c->baud);
      } else ack(c, 0x06, 0x00, true);
      return;
    case 0x04: {                                   // CFG-RST: no acknowledge
      uint16_t mask = len >= 2 ? (p[0] | p[1] << 8) : 0;
      uint8_t mode = len >= 3 ? p[2] : 0;
      if (mask == 0xFFFF) {                        // cold start
        c->ever_fixed = false; c->time_known = false; c->acq_ms = c->t_ms; c->sky = false;
      } else if (mask != 0) {                      // warm start
        c->acq_ms = c->t_ms; c->sky = false;
      }
      if (mode == 0 || mode == 4) { defaults(c); set_rate(c, 1000); banner(c); }
      printf("NEO-6M: %s start\n", mask == 0xFFFF ? "cold" : mask ? "warm" : "hot");
      return;
    }
    default:                                       // CFG-CFG, CFG-NAV5 and others
      if (len == 0 && id != 0x09) { ack(c, 0x06, id, false); return; }
      ack(c, 0x06, id, true);
      return;
    }
  }
  if (cls == 0x01 && len == 0) {
    bool is_nmea;
    int m = find_msg(cls, id, &is_nmea);
    if (m >= 0) send_ubx_nav(c, m);
    return;
  }
  if (cls == 0x0A && id == 0x04 && len == 0) send_mon_ver(c);
}

static void handle_nmea(chip_t *c, char *s) {
  // $PUBX,40,msgId,rddc,rus1,rus2,rusb,rspi*cs
  char *star = strchr(s, '*');
  if (star) {
    uint8_t ck = 0;
    for (char *p = s + 1; p < star; p++) ck ^= (uint8_t)*p;
    if (strtol(star + 1, NULL, 16) != ck) return;
    *star = 0;
  }
  if (strncmp(s, "$PUBX,40,", 9) == 0) {
    char *f = s + 9;
    char id[4] = { 0 };
    strncpy(id, f, 3);
    char *comma = strchr(f, ',');
    if (!comma) return;
    comma = strchr(comma + 1, ',');                // skip rddc
    if (!comma) return;
    int rate = atoi(comma + 1);                    // rus1
    for (int m = 0; m < M_COUNT; m++)
      if (strcmp(id, NMEA_NAME[m]) == 0) {
        c->nmea_rate[m] = (uint8_t)rate;
        printf("NEO-6M: GP%s every %d epoch(s)\n", id, rate);
      }
  }
}

static void on_rx(void *user_data, uint8_t b) {
  chip_t *c = user_data;
  switch (c->rx_state) {
  case 0:
    if (b == 0xB5) { c->rx_state = 1; return; }
    if (b == '$') { c->in_nmea = true; c->nmea_len = 0; }
    if (c->in_nmea) {
      if (b == '\r' || b == '\n') {
        c->nmea_in[c->nmea_len] = 0;
        c->in_nmea = false;
        if (c->nmea_len > 0) handle_nmea(c, c->nmea_in);
      } else if (c->nmea_len < (int)sizeof c->nmea_in - 1) {
        c->nmea_in[c->nmea_len++] = (char)b;
      }
    }
    return;
  case 1: c->rx_state = b == 0x62 ? 2 : 0; return;
  case 2: c->rx_cls = b; c->rx_state = 3; return;
  case 3: c->rx_id = b; c->rx_state = 4; return;
  case 4: c->rx_len = b; c->rx_state = 5; return;
  case 5:
    c->rx_len |= b << 8; c->rx_pos = 0;
    c->rx_state = c->rx_len > sizeof c->rx_buf ? 0 : (c->rx_len ? 6 : 7);
    return;
  case 6:
    c->rx_buf[c->rx_pos++] = b;
    if (c->rx_pos == c->rx_len) c->rx_state = 7;
    return;
  case 7: c->rx_ck_a = b; c->rx_state = 8; return;
  case 8: {
    c->rx_state = 0;
    uint8_t a = 0, k = 0;
    uint8_t h[4] = { c->rx_cls, c->rx_id, c->rx_len & 0xFF, c->rx_len >> 8 };
    for (int i = 0; i < 4; i++) { a += h[i]; k += a; }
    for (int i = 0; i < c->rx_len; i++) { a += c->rx_buf[i]; k += a; }
    if (a == c->rx_ck_a && k == b) handle_ubx(c, c->rx_cls, c->rx_id, c->rx_buf, c->rx_len);
    else printf("NEO-6M: UBX checksum error, message ignored\n");
    return;
  }
  }
}

// ---------------------------------------------------------------------------
// display: the module, then a readout
// ---------------------------------------------------------------------------

static void px(chip_t *c, int x, int y, uint8_t r, uint8_t g, uint8_t b) {
  if (x < 0 || y < 0 || x >= DISP_W || y >= DISP_H) return;
  uint8_t *p = &c->pixels[(y * DISP_W + x) * 4];
  p[0] = r; p[1] = g; p[2] = b; p[3] = 0xFF;
}

static void rect(chip_t *c, int x0, int y0, int w, int h, uint8_t r, uint8_t g, uint8_t b) {
  for (int y = y0; y < y0 + h; y++)
    for (int x = x0; x < x0 + w; x++) px(c, x, y, r, g, b);
}

// 3x5 font
static const char GLYPH_CHARS[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.:-/";
static const uint8_t GLYPHS[][5] = {
  {7,5,5,5,7}, {2,6,2,2,7}, {7,1,7,4,7}, {7,1,7,1,7}, {5,5,7,1,1},
  {7,4,7,1,7}, {7,4,7,5,7}, {7,1,1,1,1}, {7,5,7,5,7}, {7,5,7,1,7},
  {2,5,7,5,5}, {6,5,6,5,6}, {3,4,4,4,3}, {6,5,5,5,6}, {7,4,6,4,7},
  {7,4,6,4,4}, {3,4,5,5,3}, {5,5,7,5,5}, {7,2,2,2,7}, {1,1,1,5,2},
  {5,5,6,5,5}, {4,4,4,4,7}, {5,7,7,5,5}, {6,5,5,5,5}, {2,5,5,5,2},
  {6,5,6,4,4}, {2,5,5,6,3}, {6,5,6,5,5}, {3,4,2,1,6}, {7,2,2,2,2},
  {5,5,5,5,7}, {5,5,5,5,2}, {5,5,7,7,5}, {5,5,2,5,5}, {5,5,2,2,2},
  {7,1,2,4,7}, {0,0,0,0,2}, {0,2,0,2,0}, {0,0,7,0,0}, {1,1,2,4,4},
};

static void text(chip_t *c, int x, int y, const char *s, uint8_t r, uint8_t g, uint8_t b) {
  for (; *s; s++, x += 4) {
    const char *p = strchr(GLYPH_CHARS, *s);
    if (*s == ' ' || !p) continue;
    const uint8_t *gl = GLYPHS[p - GLYPH_CHARS];
    for (int row = 0; row < 5; row++)
      for (int bit = 0; bit < 3; bit++)
        if (gl[row] & (4 >> bit)) px(c, x + bit, y + row, r, g, b);
  }
}

static void draw(chip_t *c) {
  // the board
  rect(c, 0, 0, DISP_W, 36, 24, 78, 168);
  for (int i = 0; i < 4; i++) {                    // mounting holes
    int hx = i & 1 ? DISP_W - 5 : 2, hy = i & 2 ? 31 : 2;
    rect(c, hx, hy, 3, 3, 210, 200, 150);
    px(c, hx + 1, hy + 1, 20, 20, 30);
  }
  rect(c, 9, 4, 42, 28, 120, 120, 128);            // the module
  rect(c, 10, 5, 40, 26, 205, 205, 212);
  for (int x = 12; x < 49; x += 3) { px(c, x, 4, 210, 180, 90); px(c, x, 31, 210, 180, 90); }
  text(c, 18, 15, "NEO-6M", 30, 30, 40);
  bool led = c->pps_on;                            // PPS LED
  rect(c, 60, 9, 5, 4, led ? 255 : 90, led ? 60 : 20, led ? 50 : 20);
  if (led) { rect(c, 59, 8, 7, 1, 255, 120, 110); rect(c, 59, 13, 7, 1, 255, 120, 110); }
  text(c, 57, 16, "PPS", 230, 230, 240);
  for (int i = 0; i < 4; i++) rect(c, 87, 8 + i * 6, 4, 4, 220, 190, 80);   // header

  // the readout
  rect(c, 0, 36, DISP_W, DISP_H - 36, 12, 16, 24);
  char l[32], a[24], b[24];
  int used = (int)clampf(attr_read_float(c->a_sats), 0, 12);
  if (c->fix == 3) text(c, 2, 38, "3D FIX", 80, 230, 100);
  else if (c->fix == 2) text(c, 2, 38, "2D FIX", 240, 200, 60);
  else text(c, 2, 38, c->sky ? "SEARCH" : "NO FIX", 240, 80, 70);
  sprintf(l, "SAT %02d", c->fix ? used : 0);
  text(c, 70, 38, l, 200, 200, 210);

  if (c->fix) {
    double la = rep_lat(c), lo = rep_lon(c);
    fx(a, fabs(la), 5); sprintf(l, "LAT %s%c", a, la < 0 ? 'S' : 'N');
    text(c, 2, 46, l, 230, 230, 240);
    fx(a, fabs(lo), 5); sprintf(l, "LON %s%c", a, lo < 0 ? 'W' : 'E');
    text(c, 2, 53, l, 230, 230, 240);
    fx(a, rep_alt(c), 0); fx(b, speed_kmh(c), 0);
    sprintf(l, "ALT %sM", a); text(c, 2, 60, l, 150, 200, 255);
    sprintf(l, "%sKMH", b); text(c, 66, 60, l, 150, 200, 255);
  } else {
    text(c, 2, 46, "LAT --", 120, 120, 130);
    text(c, 2, 53, "LON --", 120, 120, 130);
  }
  if (c->time_known) {
    utc_t u = utc_now(c);
    sprintf(l, "%02d:%02d:%02d", u.h, u.mi, u.s); text(c, 2, 68, l, 255, 210, 120);
    sprintf(l, "%02d/%02d/%02d", u.d, u.mo, u.y % 100); text(c, 2, 74, l, 160, 140, 110);
  } else {
    text(c, 2, 68, "--:--:--", 120, 120, 130);
  }
  if (c->fix) { fx(a, heading(c), 0); sprintf(l, "HDG %s", a); text(c, 54, 68, l, 150, 200, 255); }

  for (uint32_t y = 0; y < c->fb_h && y < DISP_H; y++)
    buffer_write(c->fb, y * c->fb_w * 4, &c->pixels[y * DISP_W * 4], DISP_W * 4);
}

static void on_display(void *user_data) { draw(user_data); }

// ---------------------------------------------------------------------------

void chip_init(void) {
  chip_t *c = calloc(1, sizeof(chip_t));

  pin_init("VCC", INPUT);
  pin_init("GND", INPUT);
  c->pps = pin_init("PPS", OUTPUT_LOW);

  c->a_lat     = attr_init_float("lat", 51.4779f);
  c->a_lon     = attr_init_float("lon", -0.0015f);
  c->a_alt     = attr_init_float("altitude", 45.0f);
  c->a_speed   = attr_init_float("speed", 0.0f);
  c->a_heading = attr_init_float("heading", 0.0f);
  c->a_sats    = attr_init_float("satellites", 8.0f);
  c->a_signal  = attr_init_float("signal", 1.0f);
  c->a_noise   = attr_init_float("noise", 0.0f);
  c->baud      = attr_read(attr_init("baud", 9600));
  c->ttff_ms   = attr_read(attr_init("ttff", 3)) * 1000;

  int y = attr_read(attr_init("year", 2026)), mo = attr_read(attr_init("month", 1)), d = attr_read(attr_init("day", 1));
  int h = attr_read(attr_init("hour", 12)), mi = attr_read(attr_init("minute", 0)), s = attr_read(attr_init("second", 0));
  c->base_ms = (days_from_civil(y, mo, d) * 86400LL + h * 3600 + mi * 60 + s) * 1000LL;

  c->last_lat = attr_read_float(c->a_lat);
  c->last_lon = attr_read_float(c->a_lon);
  c->lat = c->last_lat;
  c->lon = c->last_lon;
  c->rng = 6;
  c->meas_ms = 1000;
  defaults(c);

  const uart_config_t uart = {
    .user_data = c,
    .rx = pin_init("RX", INPUT_PULLUP),
    .tx = pin_init("TX", INPUT_PULLUP),
    .baud_rate = c->baud,
    .rx_data = on_rx,
    .write_done = on_write_done,
  };
  c->uart = uart_init(&uart);

  const timer_config_t ec = { .callback = on_epoch, .user_data = c };
  c->epoch_timer = timer_init(&ec);
  const timer_config_t pc = { .callback = on_pps, .user_data = c };
  c->pps_timer = timer_init(&pc);
  const timer_config_t po = { .callback = on_pps_off, .user_data = c };
  c->pps_off_timer = timer_init(&po);
  timer_start(c->epoch_timer, c->meas_ms * 1000, true);
  timer_start(c->pps_timer, 1000000, true);

  c->sky = false;
  update_state(c);                                 // sky in view from power-up
  c->acq_ms = 0;

  // the banner comes 0.5 s after power-up, once the host is listening
  const timer_config_t bc = { .callback = on_banner, .user_data = c };
  c->banner_timer = timer_init(&bc);
  timer_start(c->banner_timer, 500000, false);

  c->fb = framebuffer_init(&c->fb_w, &c->fb_h);
  draw(c);
  const timer_config_t dc = { .callback = on_display, .user_data = c };
  c->disp_timer = timer_init(&dc);
  timer_start(c->disp_timer, 100000, true);

  printf("NEO-6M ready: %u baud, NMEA once a second\n", (unsigned)c->baud);
}
