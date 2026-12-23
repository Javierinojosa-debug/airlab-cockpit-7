#include "ui.h"
#include "board.h"
#include <ardupilotmega/mavlink.h>

#include "fonts/B612B11.h"
#include "fonts/B612B13.h"
#include "fonts/B612B16.h"
#include "fonts/B612B20.h"
#include "map.h"
#include "weather.h"
#include "traffic.h"
#include "fonts/B612B26.h"
#include "fonts/B612R11.h"
#include "fonts/B612R13.h"
#include "fonts/B612B40.h"
#include "fonts/B612B64.h"
#include <time.h>

Settings S;
FlightLog FL;
UiState U;
Store ST;

// ------------------------------------------------------------------ colores
static constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
static const uint16_t C_BG = rgb(0x05, 0x07, 0x0a);
static const uint16_t C_BAR = rgb(0x0d, 0x11, 0x17);
static const uint16_t C_PANEL = rgb(0x0d, 0x11, 0x17);
static const uint16_t C_BORDER = rgb(0x1f, 0x29, 0x33);
static const uint16_t C_LINE = rgb(0x3a, 0x46, 0x52);
static const uint16_t C_KEY = rgb(0x11, 0x18, 0x21);
static const uint16_t C_CYAN = rgb(0x4f, 0xd6, 0xff);
static const uint16_t C_GREEN = rgb(0x3f, 0xf0, 0x7a);
static const uint16_t C_GREEN_BG = rgb(0x0f, 0x3d, 0x22);
static const uint16_t C_AMBER = rgb(0xff, 0xb0, 0x20);
static const uint16_t C_AMBER_BG = rgb(0x3a, 0x2a, 0x06);
static const uint16_t C_RED = rgb(0xff, 0x4d, 0x4d);
static const uint16_t C_RED_BG = rgb(0x4a, 0x14, 0x14);
static const uint16_t C_YELLOW = rgb(0xff, 0xd4, 0x00);
static const uint16_t C_MAGENTA = rgb(0xff, 0x4f, 0xd8);
static const uint16_t C_GREY = rgb(0x8a, 0x96, 0xa3);
static const uint16_t C_LIGHT = rgb(0xc7, 0xd0, 0xd9);
static const uint16_t C_WHITE = rgb(0xe8, 0xed, 0xf2);
static const uint16_t C_SKY = rgb(0x1b, 0x78, 0xd0);
static const uint16_t C_GROUND = rgb(0x8a, 0x5a, 0x2c);
static const uint16_t C_TAPE = rgb(0x3b, 0x44, 0x4e);
static const uint16_t C_TAPE_DK = rgb(0x20, 0x26, 0x2d);
static const uint16_t C_BLACK = 0x0000;

// ------------------------------------------------------------------ zonas táctiles
enum HitId : uint8_t {
  H_NONE = 0, H_AIRCRAFT, H_PIN, H_KEY0,  // H_KEY0..H_KEY0+PG_COUNT-1 = páginas
  H_SEL_VTOL = H_KEY0 + PG_COUNT, H_SEL_QUAD, H_SEL_AUTO, H_SEL_ENTER,
  H_MAN0, H_MAN1, H_AJ_AIRCRAFT, H_AJ_PIN, H_AJ_CELLS, H_AJ_WIFI,
  H_MAP_ZIN, H_MAP_ZOUT, H_MAP_LAYER, H_METEO_HOP,
  H_MENU, H_MENU_CLOSE, H_TILE0, H_RACE_LAP = H_TILE0 + 16, H_RACE_RESET, H_MAINT0, H_HANG0 = H_MAINT0 + 4,
  H_AJ_PACK = H_HANG0 + 2
};
struct Hit { int16_t x, y, w, h; uint8_t id, region; };
static Hit hits[64];
static uint8_t nHits = 0;
static uint8_t curRegion = 0;
static void addHit(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t id) {
  if (nHits < 64) hits[nHits++] = {x, y, w, h, id, curRegion};
}
static void clearHits(uint8_t region) {
  uint8_t j = 0;
  for (uint8_t i = 0; i < nHits; i++) if (hits[i].region != region) hits[j++] = hits[i];
  nHits = j;
}

// ------------------------------------------------------------------ texto
// Las fuentes cubren Latin-1: convertimos el UTF-8 del código a Latin-1.
static const char *latin1(const char *s) {
  static char out[160];
  uint16_t j = 0;
  for (uint16_t i = 0; s[i] && j < sizeof(out) - 1; i++) {
    uint8_t c = s[i];
    if (c < 0x80) out[j++] = c;
    else if ((c & 0xE0) == 0xC0 && s[i + 1]) {
      uint16_t cp = ((c & 0x1F) << 6) | (s[i + 1] & 0x3F);
      out[j++] = cp <= 0xFF ? (char)cp : '?';
      i++;
    } else if ((c & 0xF0) == 0xE0 && s[i + 1] && s[i + 2]) {
      uint16_t cp = ((c & 0x0F) << 12) | ((s[i + 1] & 0x3F) << 6) | (s[i + 2] & 0x3F);
      if (cp == 0x2212) out[j++] = '-';            // signo menos
      else if (cp == 0x2248) out[j++] = '~';       // aproximadamente
      else if (cp == 0x2192 || cp == 0x203A) out[j++] = '>';   // flechas
      else if (cp == 0x2265 && j < sizeof(out) - 2) { out[j++] = '>'; out[j++] = '='; }   // mayor o igual
      else out[j++] = '?';
      i += 2;
    }
  }
  out[j] = 0;
  return out;
}

enum Align : uint8_t { AL_LEFT = 0, AL_CENTER, AL_RIGHT };

static int16_t textW(const char *s, const GFXfont *f) {
  int16_t x1, y1; uint16_t w, h;
  gfx->setFont(f);
  gfx->getTextBounds(latin1(s), 0, 0, &x1, &y1, &w, &h);
  return w;
}

// y = línea base
static void text(int16_t x, int16_t y, const char *s, const GFXfont *f, uint16_t color, Align al = AL_LEFT) {
  const char *l = latin1(s);
  gfx->setFont(f);
  gfx->setTextColor(color);
  if (al != AL_LEFT) {
    int16_t x1, y1; uint16_t w, h;
    gfx->getTextBounds(l, 0, 0, &x1, &y1, &w, &h);
    x -= (al == AL_CENTER) ? (int16_t)(w / 2) + x1 : (int16_t)w + x1;
  }
  gfx->setCursor(x, y);
  gfx->print(l);
}

// número con coma decimal
static const char *num(float v, uint8_t dec, const char *suffix = "") {
  static char b[4][24];
  static uint8_t k = 0;
  char *o = b[k++ & 3];
  char fmt[8];
  snprintf(fmt, sizeof(fmt), "%%.%df", dec);
  char t[16];
  snprintf(t, sizeof(t), fmt, v);
  for (char *p = t; *p; p++) if (*p == '.') *p = ',';
  snprintf(o, 24, "%s%s", t, suffix);
  return o;
}

static const char *mmss(uint32_t sec) {
  static char b[12];
  snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
  return b;
}

// ------------------------------------------------------------------ dibujo básico
static void box(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t fill, uint16_t border, int16_t r = 6) {
  gfx->fillRoundRect(x, y, w, h, r, fill);
  if (border != fill) gfx->drawRoundRect(x, y, w, h, r, border);
}

static void thickLine(float x0, float y0, float x1, float y1, uint16_t c, uint8_t t = 2) {
  if (t <= 1) { gfx->drawLine(x0, y0, x1, y1, c); return; }
  float dx = x1 - x0, dy = y1 - y0, len = sqrtf(dx * dx + dy * dy);
  if (len < 0.1f) return;
  float nx = -dy / len, ny = dx / len;
  for (int i = 0; i < t; i++) {
    float o = i - (t - 1) / 2.0f;
    gfx->drawLine(x0 + nx * o, y0 + ny * o, x1 + nx * o, y1 + ny * o, c);
  }
}

// Recorte de línea a un rectángulo (Cohen–Sutherland)
static bool clipLine(float &x0, float &y0, float &x1, float &y1, float xmin, float ymin, float xmax, float ymax) {
  auto code = [&](float x, float y) {
    int c = 0;
    if (x < xmin) c |= 1; else if (x > xmax) c |= 2;
    if (y < ymin) c |= 4; else if (y > ymax) c |= 8;
    return c;
  };
  int c0 = code(x0, y0), c1 = code(x1, y1);
  for (int it = 0; it < 8; it++) {
    if (!(c0 | c1)) return true;
    if (c0 & c1) return false;
    int c = c0 ? c0 : c1;
    float x = 0, y = 0;
    if (c & 8) { x = x0 + (x1 - x0) * (ymax - y0) / (y1 - y0); y = ymax; }
    else if (c & 4) { x = x0 + (x1 - x0) * (ymin - y0) / (y1 - y0); y = ymin; }
    else if (c & 2) { y = y0 + (y1 - y0) * (xmax - x0) / (x1 - x0); x = xmax; }
    else { y = y0 + (y1 - y0) * (xmin - x0) / (x1 - x0); x = xmin; }
    if (c == c0) { x0 = x; y0 = y; c0 = code(x0, y0); }
    else { x1 = x; y1 = y; c1 = code(x1, y1); }
  }
  return false;
}

static void bar(int16_t x, int16_t y, int16_t w, int16_t h, float frac, uint16_t color) {
  frac = constrain(frac, 0.0f, 1.0f);
  gfx->fillRect(x, y, w, h, C_BORDER);
  gfx->fillRect(x, y, (int16_t)(w * frac), h, color);
}

static uint16_t sevColor(float v, float amber, float red) {
  return v >= red ? C_RED : (v >= amber ? C_AMBER : C_GREEN);
}


// ------------------------------------------------------------------ batería
// Celdas: las del ajuste o, en AUTOMÁTICO (0), deducidas de la tensión (máx. 4,35 V por celda).
static uint8_t cellCount() {
  if (S.cells) return S.cells;
  static uint8_t detected = 0;
  static uint32_t lastSys = 0;
  // Más de 5 s sin datos de batería (dron apagado o batería cambiada): volver a detectar
  if (!T.tSys || (lastSys && T.tSys - lastSys > 5000)) detected = 0;
  lastSys = T.tSys;
  if (!detected && T.voltage > 2.5f) detected = (uint8_t)ceilf(T.voltage / 4.35f);
  return detected ? detected : 1;
}
static float cellV() { return T.voltage / cellCount(); }
// Carga estimada por la tensión de cada celda (curva LiPo en reposo). Betaflight manda un % que
// solo cuenta los mAh gastados desde que se encendió, así que no sirve para saber la carga real.
static int pctFromCell(float c) {
  static const float v[] = {3.27f, 3.61f, 3.69f, 3.71f, 3.73f, 3.75f, 3.77f, 3.79f, 3.80f, 3.82f, 3.84f,
                            3.85f, 3.87f, 3.91f, 3.95f, 3.98f, 4.02f, 4.08f, 4.11f, 4.15f, 4.20f};
  if (c <= v[0]) return 0;
  for (int i = 1; i < 21; i++) {
    if (c <= v[i]) return (int)roundf(5 * (i - 1) + 5 * (c - v[i - 1]) / (v[i] - v[i - 1]));
  }
  return 100;
}
static int battPct() {
  if (T.voltage < 2.5f || !fresh(T.tSys, 5000)) return -1;
  return pctFromCell(cellV());
}

VehicleKind activeKind() {
  if (S.acOverride == 1) return VK_VTOL;
  if (S.acOverride == 2) return VK_QUAD;
  return T.detected == VK_QUAD ? VK_QUAD : VK_VTOL;
}

static bool isQuad() { return activeKind() == VK_QUAD; }

static float speedValue() { return isQuad() ? T.groundspeed : T.airspeed; }

// ------------------------------------------------------------------ barra superior
static void drawTopBar() {
  gfx->fillRect(0, 0, SCREEN_W, 34, C_BAR);
  gfx->drawFastHLine(0, 34, SCREEN_W, C_BORDER);
  text(12, 23, "AIRLAB", &B612B13, C_CYAN);

  const char *name = isQuad() ? "DRON 4 MOTORES" : "STALLION VTOL";
  int16_t w = textW(name, &B612R11) + 34;
  box(78, 5, w, 24, C_KEY, C_LINE, 12);
  text(90, 22, name, &B612R11, C_WHITE);
  gfx->fillTriangle(78 + w - 18, 14, 78 + w - 10, 14, 78 + w - 14, 20, C_CYAN);
  addHit(70, 0, w + 16, 34, H_AIRCRAFT);

  int16_t x = 78 + w + 10;
  if (fresh(T.tHeartbeat)) {
    int16_t mw = textW(T.mode, &B612B11) + 14;
    box(x, 7, mw, 20, C_GREEN_BG, C_GREEN_BG, 4);
    text(x + 7, 22, T.mode, &B612B11, C_GREEN);
    x += mw + 6;
    const char *arm = T.armed ? "ARMADO" : "DESARMADO";
    int16_t aw = textW(arm, &B612B11) + 14;
    box(x, 7, aw, 20, T.armed ? C_RED_BG : C_GREEN_BG, T.armed ? C_RED_BG : C_GREEN_BG, 4);
    text(x + 7, 22, arm, &B612B11, T.armed ? C_RED : C_GREEN);
  }

  // Botón MÁS (menú de pantallas extra)
  const bool mOn = U.menuOpen || U.xpage != XP_NONE;
  box(SCREEN_W - 74, 4, 68, 26, mOn ? C_CYAN : C_KEY, mOn ? C_CYAN : C_LINE, 5);
  for (int i = 0; i < 3; i++) gfx->fillRect(SCREEN_W - 64, 10 + i * 6, 16, 3, mOn ? C_BG : C_WHITE);
  text(SCREEN_W - 42, 22, "MÁS", &B612B11, mOn ? C_BG : C_WHITE);
  addHit(SCREEN_W - 84, 0, 84, 34, H_MENU);

  // Derecha: enlace, GPS, batería
  char b[40];
  int16_t rx = SCREEN_W - 86;
  if (fresh(T.tSys, 5000)) {
    snprintf(b, sizeof(b), "%s", num(T.voltage, 1, " V"));
    float perCell = cellV();
    text(rx, 23, b, &B612R13, perCell < 3.5f ? C_RED : (perCell < 3.65f ? C_AMBER : C_GREEN), AL_RIGHT);
    rx -= textW(b, &B612R13) + 14;
  }
  if (T.tGps) {
    snprintf(b, sizeof(b), "GPS %u sat", T.sats);
    text(rx, 23, b, &B612R13, T.fixType >= 3 ? C_LIGHT : C_AMBER, AL_RIGHT);
    rx -= textW(b, &B612R13) + 14;
  }
  if (linkAlive()) snprintf(b, sizeof(b), "%s %u/s", T.protocol == PR_CRSF ? "CRSF" : "MAVLINK", T.msgsPerSec);
  else snprintf(b, sizeof(b), "%s", U.wifiConnected ? "SIN TELEMETRÍA" : "SIN WIFI");
  text(rx, 23, b, &B612R13, linkAlive() ? C_LIGHT : C_RED, AL_RIGHT);
}

// ------------------------------------------------------------------ PFD
static void drawPFD(int16_t ox, int16_t oy) {
  // ox, oy: esquina del recuadro de 360x354
  box(ox, oy, 360, 354, C_BLACK, C_BORDER, 6);
  const int16_t X = ox + 1, Y = oy + 1;      // origen interior (358x352)
  const float cx = X + 175, cy = Y + 160;
  const int16_t ax0 = X + 58, ay0 = Y + 32, ax1 = X + 289, ay1 = Y + 299;  // zona de actitud
  const bool q = isQuad();
  const bool att = fresh(T.tAttitude);

  // FMA
  const char *f2;
  uint16_t c2 = C_GREEN;
  if (q) { f2 = T.fixType >= 3 ? "GPS 3D" : "SIN GPS"; if (T.fixType < 3) c2 = C_AMBER; }
  else f2 = T.vtolMode ? "VTOL" : "AVIÓN";
  text(X + 60, Y + 20, fresh(T.tHeartbeat) ? T.mode : "---", &B612B13, C_GREEN, AL_CENTER);
  text(X + 180, Y + 20, fresh(T.tHeartbeat) ? f2 : "---", &B612B13, c2, AL_CENTER);
  text(X + 298, Y + 20, linkAlive() ? (T.protocol == PR_CRSF ? "CRSF" : "MAVLINK") : "SIN DATOS", &B612B13, linkAlive() ? C_CYAN : C_RED, AL_CENTER);
  gfx->drawFastVLine(X + 120, Y + 4, 20, C_GREY);
  gfx->drawFastVLine(X + 240, Y + 4, 20, C_GREY);
  gfx->drawFastHLine(X, Y + 28, 358, C_GREY);

  // Actitud
  const float pk = 4.0f;  // px por grado
  float r = T.roll * DEG_TO_RAD;
  float sr = sinf(r), cr = cosf(r), tn = tanf(r);
  float hx = cx + sr * T.pitch * pk, hy = cy + cr * T.pitch * pk;
  if (att) {
    for (int16_t x = ax0; x <= ax1; x++) {
      float yh = hy - (x - hx) * tn;
      int16_t yi = (int16_t)constrain(yh, (float)ay0, (float)ay1 + 1);
      if (yi > ay0) gfx->drawFastVLine(x, ay0, yi - ay0, C_SKY);
      if (yi <= ay1) gfx->drawFastVLine(x, yi, ay1 - yi + 1, C_GROUND);
    }
    // línea de horizonte
    float lx0 = ax0, ly0 = hy - (ax0 - hx) * tn, lx1 = ax1, ly1 = hy - (ax1 - hx) * tn;
    if (clipLine(lx0, ly0, lx1, ly1, ax0, ay0, ax1, ay1)) thickLine(lx0, ly0, lx1, ly1, C_WHITE, 2);
    // escala de cabeceo
    float dx = cr, dy = -sr, nx = sr, ny = cr;
    for (float p = -20; p <= 20.01f; p += 2.5f) {
      if (fabsf(p) < 0.1f) continue;
      float d = (T.pitch - p) * pk;
      float px = cx + nx * d, py = cy + ny * d;
      float L = fmodf(fabsf(p), 10) < 0.1f ? 60 : (fmodf(fabsf(p), 5) < 0.1f ? 30 : 14);
      float x0 = px - dx * L / 2, y0 = py - dy * L / 2, x1 = px + dx * L / 2, y1 = py + dy * L / 2;
      if (clipLine(x0, y0, x1, y1, ax0 + 2, ay0 + 66, ax1 - 2, ay1 - 2)) thickLine(x0, y0, x1, y1, C_WHITE, 2);
      if (L >= 60) {
        char lb[4]; snprintf(lb, sizeof(lb), "%d", (int)fabsf(p));
        for (int s = -1; s <= 1; s += 2) {
          float tx = px + dx * s * (L / 2 + 13), ty = py + dy * s * (L / 2 + 13);
          if (tx > ax0 + 8 && tx < ax1 - 8 && ty > ay0 + 72 && ty < ay1 - 4) text(tx, ty + 4, lb, &B612R11, C_WHITE, AL_CENTER);
        }
      }
    }
    // escala de alabeo
    const float R = 100;
    for (int a = -60; a < 60; a += 3) {
      float a0 = a * DEG_TO_RAD, a1 = (a + 3) * DEG_TO_RAD;
      thickLine(cx + R * sinf(a0), cy - R * cosf(a0), cx + R * sinf(a1), cy - R * cosf(a1), C_WHITE, 2);
    }
    const int ticks[] = {10, 20, 30, 45, 60};
    const int lens[] = {7, 7, 12, 7, 12};
    for (int i = 0; i < 5; i++) for (int s = -1; s <= 1; s += 2) {
      float a = s * ticks[i] * DEG_TO_RAD;
      thickLine(cx + R * sinf(a), cy - R * cosf(a), cx + (R + lens[i]) * sinf(a), cy - (R + lens[i]) * cosf(a), C_WHITE, 2);
    }
    gfx->fillTriangle(cx, cy - R - 1, cx - 7, cy - R - 12, cx + 7, cy - R - 12, C_YELLOW);
    // puntero de alabeo (gira con el horizonte)
    float a = -r, ca = cosf(a), sa = sinf(a);
    auto rot = [&](float px, float py, float &ox2, float &oy2) {
      float ddx = px - cx, ddy = py - cy;
      ox2 = cx + ddx * ca - ddy * sa; oy2 = cy + ddx * sa + ddy * ca;
    };
    float p1x, p1y, p2x, p2y, p3x, p3y;
    rot(cx, cy - R + 2, p1x, p1y); rot(cx - 7, cy - R + 13, p2x, p2y); rot(cx + 7, cy - R + 13, p3x, p3y);
    gfx->fillTriangle(p1x, p1y, p2x, p2y, p3x, p3y, C_YELLOW);
  } else {
    gfx->fillRect(ax0, ay0, ax1 - ax0 + 1, ay1 - ay0 + 1, C_BLACK);
    box(cx - 30, cy - 18, 60, 36, C_RED_BG, C_RED, 4);
    text(cx, cy + 8, "ATT", &B612B20, C_RED, AL_CENTER);
  }
  // símbolo del avión
  gfx->fillRect(X + 104, cy - 4, 43, 9, C_BLACK);
  gfx->fillRect(X + 139, cy - 4, 8, 17, C_BLACK);
  gfx->drawRect(X + 104, cy - 4, 43, 9, C_YELLOW);
  gfx->drawRect(X + 139, cy - 4, 8, 17, C_YELLOW);
  gfx->fillRect(X + 204, cy - 4, 43, 9, C_BLACK);
  gfx->fillRect(X + 204, cy - 4, 8, 17, C_BLACK);
  gfx->drawRect(X + 204, cy - 4, 43, 9, C_YELLOW);
  gfx->drawRect(X + 204, cy - 4, 8, 17, C_YELLOW);
  gfx->fillRect(cx - 5, cy - 5, 11, 11, C_BLACK);
  gfx->drawRect(cx - 5, cy - 5, 11, 11, C_YELLOW);
  gfx->drawRect(cx - 4, cy - 4, 9, 9, C_YELLOW);

  // Cinta de velocidad (m/s)
  float v = speedValue();
  gfx->fillRect(X, ay0, 52, ay1 - ay0 + 1, C_TAPE);
  float y0px = cy + v * 12;
  if (y0px < ay1) gfx->fillRect(X, max((int16_t)y0px, ay0), 52, ay1 - max((int16_t)y0px, ay0) + 1, C_TAPE_DK);
  for (int s = (int)floorf(v - 12); s <= (int)ceilf(v + 12); s++) {
    if (s < 0) continue;
    float y = cy - (s - v) * 12;
    if (y < ay0 + 14 || y > ay1 - 2) continue;
    gfx->drawFastHLine(X + (s % 5 ? 44 : 38), y, s % 5 ? 8 : 14, C_WHITE);
    if (s % 5 == 0 && fabsf(s - v) > 1.5f) { char lb[6]; snprintf(lb, sizeof(lb), "%d", s); text(X + 34, y + 5, lb, &B612R13, C_WHITE, AL_RIGHT); }
  }
  text(X + 26, ay0 + 11, q ? "GS m/s" : "IAS m/s", &B612R11, C_LIGHT, AL_CENTER);
  gfx->fillRect(X + 1, cy - 12, 40, 25, C_BLACK);
  gfx->fillTriangle(X + 41, cy - 12, X + 51, cy, X + 41, cy + 12, C_BLACK);
  gfx->drawFastHLine(X + 1, cy - 12, 40, C_YELLOW); gfx->drawFastHLine(X + 1, cy + 12, 40, C_YELLOW);
  gfx->drawFastVLine(X + 1, cy - 12, 25, C_YELLOW);
  gfx->drawLine(X + 41, cy - 12, X + 51, cy, C_YELLOW); gfx->drawLine(X + 41, cy + 12, X + 51, cy, C_YELLOW);
  text(X + 38, cy + 7, fresh(T.tHud) ? num(v, 1) : "--", &B612B16, C_WHITE, AL_RIGHT);

  // Cinta de altura (m sobre casa)
  float alt = T.altRel;
  const int16_t tx = X + 294;
  gfx->fillRect(tx, ay0, 44, ay1 - ay0 + 1, C_TAPE);
  for (int s = (int)floorf(alt - 24); s <= (int)ceilf(alt + 24); s++) {
    float y = cy - (s - alt) * 6;
    if (y < ay0 + 14 || y > ay1 - 2) continue;
    gfx->drawFastHLine(tx, y, s % 5 ? 6 : 10, C_WHITE);
    if (s % 5 == 0 && fabsf(s - alt) > 3) { char lb[8]; snprintf(lb, sizeof(lb), "%d", s); text(tx + 40, y + 5, lb, &B612R13, C_WHITE, AL_RIGHT); }
  }
  text(tx + 22, ay0 + 11, "ALT m", &B612R11, C_LIGHT, AL_CENTER);
  gfx->fillRect(tx + 10, cy - 13, 35, 27, C_BLACK);
  gfx->fillTriangle(tx + 10, cy - 13, tx + 2, cy, tx + 10, cy + 13, C_BLACK);
  gfx->drawFastHLine(tx + 10, cy - 13, 35, C_YELLOW); gfx->drawFastHLine(tx + 10, cy + 13, 35, C_YELLOW);
  gfx->drawLine(tx + 10, cy - 13, tx + 2, cy, C_YELLOW); gfx->drawLine(tx + 10, cy + 13, tx + 2, cy, C_YELLOW);
  { char lb[8]; snprintf(lb, sizeof(lb), "%d", (int)roundf(alt)); text(tx + 42, cy + 7, fresh(T.tPos) ? lb : "--", &B612B16, C_GREEN, AL_RIGHT); }

  // Variómetro
  const int16_t vx = X + 341;
  gfx->fillRect(vx, Y + 70, 17, 180, C_TAPE_DK);
  const float vs[] = {2, 1, 0.5f, -0.5f, -1, -2};
  for (float s : vs) {
    float y = cy - constrain(s, -2.5f, 2.5f) * 25;
    gfx->drawFastHLine(vx, y, fabsf(s) < 1 ? 5 : 8, C_WHITE);
  }
  gfx->drawFastHLine(vx, cy, 6, C_YELLOW);
  float vy = cy - constrain(T.climb, -3.0f, 3.0f) * 25;
  thickLine(X + 357, cy, vx + 2, vy, C_GREEN, 3);

  // Cinta de rumbo
  const int16_t hy0 = Y + 304;
  gfx->fillRect(ax0, hy0, ax1 - ax0 + 1, 26, C_TAPE);
  float hdg = T.heading;
  for (int h = ((int)hdg / 5) * 5 - 30; h <= (int)hdg + 30; h += 5) {
    float x = cx + (h - hdg) * 4;
    if (x < ax0 + 2 || x > ax1 - 2) continue;
    gfx->drawFastVLine(x, hy0, h % 10 ? 6 : 10, C_WHITE);
    if (h % 10 == 0 && fabsf(h - hdg) > 7) {
      char lb[4]; snprintf(lb, sizeof(lb), "%02d", ((h % 360 + 360) % 360) / 10);
      text(x, hy0 + 23, lb, &B612R11, C_WHITE, AL_CENTER);
    }
  }
  if (T.groundspeed > 1.0f) {
    float d = T.cog - hdg;
    while (d > 180) d -= 360;
    while (d < -180) d += 360;
    float tx2 = cx + d * 4;
    if (tx2 > ax0 + 6 && tx2 < ax1 - 6) {
      gfx->drawLine(tx2, hy0 + 2, tx2 + 4, hy0 + 8, C_GREEN); gfx->drawLine(tx2 + 4, hy0 + 8, tx2, hy0 + 14, C_GREEN);
      gfx->drawLine(tx2, hy0 + 14, tx2 - 4, hy0 + 8, C_GREEN); gfx->drawLine(tx2 - 4, hy0 + 8, tx2, hy0 + 2, C_GREEN);
    }
  }
  gfx->fillRect(cx - 18, hy0 + 8, 36, 19, C_BLACK);
  gfx->drawRect(cx - 18, hy0 + 8, 36, 19, C_YELLOW);
  { char lb[6]; snprintf(lb, sizeof(lb), "%03d", ((int)hdg % 360 + 360) % 360); text(cx, hy0 + 23, fresh(T.tHud) ? lb : "---", &B612B13, C_WHITE, AL_CENTER); }
  thickLine(cx, ay1 + 1, cx, hy0 + 8, C_YELLOW, 3);

  // Fila inferior
  char b[32];
  snprintf(b, sizeof(b), "GS %s", num(T.groundspeed, 1));
  text(X + 4, Y + 347, b, &B612R11, C_MAGENTA);
  snprintf(b, sizeof(b), "V/S %s%s m/s", T.climb >= 0 ? "+" : "", num(T.climb, 1));
  text(cx, Y + 347, b, &B612R11, C_GREEN, AL_CENTER);
  text(X + 354, Y + 347, "REF HOME", &B612R11, C_CYAN, AL_RIGHT);
}

// ------------------------------------------------------------------ tarjetas reutilizables
static void card(int16_t x, int16_t y, int16_t w, int16_t h, const char *label, const char *value, uint16_t vcolor, const char *sub = nullptr) {
  box(x, y, w, h, C_PANEL, C_BORDER, 6);
  text(x + 8, y + 15, label, &B612R11, C_GREY);
  text(x + 8, y + 37, value, &B612B16, vcolor);
  if (sub) text(x + 8, y + 54, sub, &B612R11, C_LIGHT);
}

static void kv(int16_t x, int16_t y, int16_t w, const char *k, const char *v, uint16_t vc = C_WHITE) {
  text(x, y, k, &B612R11, C_GREY);
  text(x + w, y, v, &B612R11, vc, AL_RIGHT);
}

// ------------------------------------------------------------------ ND
static void drawND(int16_t x, int16_t y, int16_t w, int16_t h) {
  const bool q = isQuad();
  const float hdg = T.heading;
  const float R = 86;
  const float cx = x + 124, cy = y + 150;
  char b[40];

  // textos superiores
  snprintf(b, sizeof(b), "GS %s", num(T.groundspeed, 1)); text(x + 4, y + 14, b, &B612R11, C_WHITE);
  if (q) snprintf(b, sizeof(b), "V/S %s%s", T.climb >= 0 ? "+" : "", num(T.climb, 1));
  else snprintf(b, sizeof(b), "TAS %s", num(T.airspeed, 1));
  text(x + 4, y + 28, b, &B612R11, C_WHITE);
  if (fresh(T.tWind, 10000)) {
    snprintf(b, sizeof(b), "%03d°/%d", (int)T.windDir, (int)roundf(T.windSpeed * 3.6f));
    text(x + 4, y + 42, b, &B612R11, C_GREEN);
    float wa = (T.windDir + 180 - hdg) * DEG_TO_RAD;   // hacia dónde sopla, relativo al morro
    float ax = x + 22, ay = y + 62;
    float ex = ax + sinf(wa) * 12, ey = ay - cosf(wa) * 12;
    thickLine(ax - sinf(wa) * 12, ay + cosf(wa) * 12, ex, ey, C_GREEN, 2);
    gfx->fillCircle(ex, ey, 3, C_GREEN);
  }
  if (T.hasHome && fresh(T.tPos)) {
    text(x + 244, y + 14, "HOME", &B612R11, C_CYAN, AL_RIGHT);
    snprintf(b, sizeof(b), "%d m", (int)T.homeDist);
    text(x + 244, y + 28, b, &B612R11, C_GREEN, AL_RIGHT);
  }

  // rosa con rumbo arriba
  for (int a = 0; a < 360; a += 3) {
    float a0 = a * DEG_TO_RAD, a1 = (a + 3) * DEG_TO_RAD;
    gfx->drawLine(cx + R * sinf(a0), cy - R * cosf(a0), cx + R * sinf(a1), cy - R * cosf(a1), C_WHITE);
  }
  for (int a = 0; a < 360; a += 10) {
    float a0 = a * DEG_TO_RAD;
    gfx->drawPixel(cx + R / 2 * sinf(a0), cy - R / 2 * cosf(a0), C_GREY);
  }
  for (int bdeg = 0; bdeg < 360; bdeg += 5) {
    float a = (bdeg - hdg) * DEG_TO_RAD;
    float l = bdeg % 10 ? 5 : 9;
    gfx->drawLine(cx + R * sinf(a), cy - R * cosf(a), cx + (R - l) * sinf(a), cy - (R - l) * cosf(a), C_WHITE);
    if (bdeg % 30 == 0) {
      char lb[4]; snprintf(lb, sizeof(lb), "%d", bdeg / 10);
      text(cx + (R - 20) * sinf(a), cy - (R - 20) * cosf(a) + 5, lb, &B612R11, C_WHITE, AL_CENTER);
    }
  }
  gfx->fillTriangle(cx, cy - R - 2, cx - 6, cy - R - 11, cx + 6, cy - R - 11, C_YELLOW);

  // alcance automático
  float range = 200;
  if (T.hasHome) { const float rs[] = {200, 500, 1000, 2000, 5000, 10000}; for (float r2 : rs) { range = r2; if (T.homeDist < r2 * 0.9f) break; } }
  snprintf(b, sizeof(b), "%d", (int)(range / 2));
  text(cx - R / 2 + 4, cy + 4, b, &B612R11, C_CYAN);

  // trayectoria
  if (T.groundspeed > 1.0f) {
    float a = (T.cog - hdg) * DEG_TO_RAD;
    thickLine(cx, cy, cx + R * sinf(a), cy - R * cosf(a), C_GREEN, 2);
  }
  // casa
  if (T.hasHome && fresh(T.tPos)) {
    float a = (T.homeBearing - hdg) * DEG_TO_RAD;
    float rr = min(T.homeDist / range, 1.0f) * R;
    float hx = cx + rr * sinf(a), hy = cy - rr * cosf(a);
    for (int i = 0; i < 10; i++) {
      float t0 = i / 10.0f, t1 = (i + 0.5f) / 10.0f;
      gfx->drawLine(cx + (hx - cx) * t0, cy + (hy - cy) * t0, cx + (hx - cx) * t1, cy + (hy - cy) * t1, C_MAGENTA);
    }
    gfx->fillCircle(hx, hy, 7, C_BLACK);
    gfx->drawCircle(hx, hy, 7, C_CYAN);
    text(hx, hy + 4, "H", &B612B11, C_CYAN, AL_CENTER);
  }
  // avión
  thickLine(cx, cy - 12, cx, cy + 14, C_YELLOW, 3);
  thickLine(cx - 12, cy - 2, cx + 12, cy - 2, C_YELLOW, 3);
  thickLine(cx - 5, cy + 12, cx + 5, cy + 12, C_YELLOW, 3);

  // tarjetas
  int16_t cx2 = x + 256, cw = w - 256;
  if (cw > 230) cw = 230;
  int16_t ch = (h - 18) / 4;
  float perCell = cellV();
  int bp = battPct();
  snprintf(b, sizeof(b), "%d %%", bp >= 0 ? bp : 0);
  char sub[32]; snprintf(sub, sizeof(sub), "%s · %s", num(T.voltage, 1, " V"), num(T.current, 0, " A"));
  {
    // Tarjeta de batería como en el diseño: celdas en el título, % grande, corriente al lado y barra
    const bool ok = fresh(T.tSys, 5000);
    const uint16_t bc = perCell < 3.5f ? C_RED : (bp >= 0 && bp < 25 ? C_AMBER : C_GREEN);
    char ttl[20]; snprintf(ttl, sizeof(ttl), "BATERÍA %dS", cellCount());
    box(cx2, y, cw, ch, C_PANEL, C_BORDER, 6);
    text(cx2 + 8, y + 15, ok ? ttl : "BATERÍA", &B612R11, C_GREY);
    text(cx2 + 8, y + 39, ok ? b : "--", &B612B20, bc);
    if (ok) {
      int16_t pw = textW(b, &B612B20);
      text(cx2 + 16 + pw, y + 37, num(T.current, 0, " A"), &B612R13, C_LIGHT);
      text(cx2 + cw - 8, y + 37, num(T.voltage, 1, " V"), &B612R13, C_LIGHT, AL_RIGHT);
      int16_t bw = cw - 16, fill = bp > 0 ? bw * bp / 100 : 0;
      gfx->fillRoundRect(cx2 + 8, y + ch - 14, bw, 6, 3, C_BORDER);
      if (fill > 0) gfx->fillRoundRect(cx2 + 8, y + ch - 14, fill, 6, 3, bc);
    }
  }
  if (q) card(cx2, y + ch + 6, cw, ch, "MODO DE VUELO", fresh(T.tHeartbeat) ? T.mode : "---", C_YELLOW,
              fresh(T.tHeartbeat) && T.modeSub[0] ? T.modeSub : nullptr);
  else card(cx2, y + ch + 6, cw, ch, "CONFIGURACIÓN", T.vtolMode ? "VTOL" : "AVIÓN", C_YELLOW, T.vtolMode ? "motores en vertical" : "vuelo de crucero");
  uint32_t ft = U.armedSince ? (millis() - U.armedSince) / 1000 : U.lastFlightSec;
  card(cx2, y + 2 * (ch + 6), cw, ch, "TIEMPO DE VUELO", mmss(ft), C_WHITE, U.armedSince ? "en vuelo" : "último vuelo");
  if (T.hasHome) { snprintf(b, sizeof(b), "%d m · %03d°", (int)T.homeDist, (int)T.homeBearing); }
  card(cx2, y + 3 * (ch + 6), cw, ch, "CASA", T.hasHome ? b : "sin posición", C_CYAN);
}

// ------------------------------------------------------------------ ENG
static void gauge(float cx, float cy, float frac, uint16_t col, const char *val) {
  const float r = 38;
  for (int i = 0; i < 48; i++) {
    float a0 = (150 + i * 5) * DEG_TO_RAD, a1 = (150 + (i + 1) * 5) * DEG_TO_RAD;
    bool on = (i + 1) / 48.0f <= frac + 0.001f;
    thickLine(cx + r * cosf(a0), cy + r * sinf(a0), cx + r * cosf(a1), cy + r * sinf(a1), on ? col : C_LINE, 5);
  }
  float ar = (150 + 240 * 0.95f) * DEG_TO_RAD;
  thickLine(cx + r * cosf(ar), cy + r * sinf(ar), cx + (r + 8) * cosf(ar), cy + (r + 8) * sinf(ar), C_RED, 3);
  float an = (150 + 240 * constrain(frac, 0.0f, 1.0f)) * DEG_TO_RAD;
  thickLine(cx, cy, cx + (r - 6) * cosf(an), cy + (r - 6) * sinf(an), C_WHITE, 3);
  gfx->fillCircle(cx, cy, 3, C_WHITE);
  gfx->fillRect(cx - 28, cy + 12, 56, 22, C_BLACK);
  gfx->drawRect(cx - 28, cy + 12, 56, 22, C_LINE);
  text(cx, cy + 29, val, &B612B13, col, AL_CENTER);
}

static void drawENG(int16_t x, int16_t y, int16_t w, int16_t h) {
  const bool q = isQuad();
  const int n = q ? 4 : 3;
  const char *namesV[] = {"M1", "M2", "M3"};
  const char *namesQ[] = {"M1", "M2", "M3", "M4"};
  char b[64];
  if (fresh(T.tEsc, 2000)) {
    const float RPM_FULL = 30000;   // RPM que se toman como 100 % en el indicador
    int16_t colw = w / n;
    uint16_t mx = 0, mn = 65535; uint32_t sum = 0;
    for (int i = 0; i < n; i++) { mx = max(mx, T.escRpm[i]); mn = min(mn, T.escRpm[i]); sum += T.escRpm[i]; }
    float mean = sum / (float)n;
    for (int i = 0; i < n; i++) {
      float gx = x + colw * i + colw / 2;
      text(gx, y + 12, q ? namesQ[i] : namesV[i], &B612R11, C_LIGHT, AL_CENTER);
      float frac = T.escRpm[i] / RPM_FULL;
      uint16_t col = (mean > 1000 && T.escRpm[i] > mean * 1.12f) ? C_AMBER : C_GREEN;
      snprintf(b, sizeof(b), "%d", (int)(frac * 100));
      gauge(gx, y + 62, frac, col, b);
      text(gx, y + 118, "% RPM", &B612R11, C_GREY, AL_CENTER);
    }
    int16_t ty = y + 140;
    gfx->drawFastHLine(x, ty - 12, w, C_BORDER);
    const char *rows[] = {"RPM", "TEMP ESC", "CORRIENTE"};
    for (int rI = 0; rI < 3; rI++) {
      text(x + 2, ty + rI * 18, rows[rI], &B612R11, C_GREY);
      for (int i = 0; i < n; i++) {
        float gx = x + 70 + (w - 70) / n * i + (w - 70) / n / 2;
        if (rI == 0) snprintf(b, sizeof(b), "%u", T.escRpm[i]);
        else if (rI == 1) snprintf(b, sizeof(b), "%u °C", T.escTemp[i]);
        else snprintf(b, sizeof(b), "%s", num(T.escCurrent[i], 1, " A"));
        text(gx, ty + rI * 18, b, &B612R11, rI == 1 ? sevColor(T.escTemp[i], 70, 90) : C_GREEN, AL_CENTER);
      }
    }
    gfx->drawFastHLine(x, ty + 46, w, C_BORDER);
    if (T.armed && mean > 1000 && (mx - mn) > mean * 0.15f) {
      int hi = 0; for (int i = 1; i < n; i++) if (T.escRpm[i] > T.escRpm[hi]) hi = i;
      box(x, ty + 56, w, 26, C_AMBER_BG, C_AMBER_BG, 6);
      snprintf(b, sizeof(b), "M%d trabaja más que el resto: revisar CG", hi + 1);
      text(x + 8, ty + 74, b, &B612R11, C_AMBER);
    } else {
      box(x, ty + 56, w, 26, rgb(0x0f, 0x2a, 0x1a), rgb(0x0f, 0x2a, 0x1a), 6);
      text(x + 8, ty + 74, "Motores equilibrados", &B612R11, C_GREEN);
    }
  } else {
    // Sin telemetría de ESC: gas total del VFR_HUD
    text(x + w / 2, y + 14, "GAS TOTAL", &B612R11, C_LIGHT, AL_CENTER);
    snprintf(b, sizeof(b), "%u", T.throttle);
    gauge(x + w / 2, y + 70, T.throttle / 100.0f, C_GREEN, fresh(T.tHud) ? b : "--");
    text(x + w / 2, y + 128, "% GAS", &B612R11, C_GREY, AL_CENTER);
    box(x, y + 150, w, 70, C_PANEL, C_BORDER, 6);
    text(x + 10, y + 172, "Sin RPM por motor: la controladora no envía", &B612R11, C_LIGHT);
    text(x + 10, y + 190, "ESC_TELEMETRY. Con ESC BLHeli32 y su cable de", &B612R11, C_LIGHT);
    text(x + 10, y + 208, "telemetría salen RPM, temperatura y corriente.", &B612R11, C_LIGHT);
    snprintf(b, sizeof(b), "%d motores · %s", n, q ? "cuadricóptero" : "tilt-rotor");
    text(x + 10, y + 244, b, &B612R11, C_GREY);
  }
}

// ------------------------------------------------------------------ ELEC
static void drawELEC(int16_t x, int16_t y, int16_t w, int16_t h) {
  const bool q = isQuad();
  char b[48];
  int16_t bw = 240, bx = x + (w - bw) / 2;
  box(bx, y, bw, 62, C_BLACK, C_GREEN, 4);
  snprintf(b, sizeof(b), "BAT %dS%s", cellCount(), S.cells ? "" : " (auto)");
  text(bx + bw / 2, y + 18, b, &B612B13, C_WHITE, AL_CENTER);
  snprintf(b, sizeof(b), "%s · %s", num(T.voltage, 1, " V"), num(T.current, 1, " A"));
  text(bx + bw / 2, y + 36, fresh(T.tSys, 5000) ? b : "sin datos", &B612R13, C_GREEN, AL_CENTER);
  if (T.mahUsed >= 0) snprintf(b, sizeof(b), "%ld mAh · %s/celda", (long)T.mahUsed, num(cellV(), 2, " V"));
  else snprintf(b, sizeof(b), "%s/celda", num(cellV(), 2, " V"));
  text(bx + bw / 2, y + 53, b, &B612R11, C_LIGHT, AL_CENTER);
  gfx->fillRect(x + w / 2 - 1, y + 62, 2, 16, C_GREEN);
  int16_t pw = w * 86 / 100, px = x + (w - pw) / 2;
  box(px, y + 78, pw, 24, C_BLACK, C_GREEN, 4);
  text(x + w / 2, y + 95, q ? "PDB / CONTROLADORA" : "PDB COREWING", &B612B11, C_WHITE, AL_CENTER);

  const int n = q ? 2 : 3;
  const char *labels[3]; float vals[3]; int k = 0;
  labels[k] = q ? "ESC x4" : "ESC x3"; vals[k++] = T.voltage;
  if (!q) { labels[k] = "SERVOS"; vals[k++] = T.vservo; }
  labels[k] = "FC 5V"; vals[k++] = T.vcc;
  int16_t gap = 8, ow = (pw - gap * (n - 1)) / n;
  for (int i = 0; i < n; i++) {
    int16_t ox = px + i * (ow + gap);
    gfx->fillRect(ox + ow / 2 - 1, y + 102, 2, 16, C_GREEN);
    box(ox, y + 118, ow, 44, C_BLACK, C_LINE, 4);
    text(ox + ow / 2, y + 136, labels[i], &B612B11, C_WHITE, AL_CENTER);
    text(ox + ow / 2, y + 154, vals[i] > 0.1f ? num(vals[i], 1, " V") : (T.protocol == PR_CRSF ? "no lo envía BF" : "sin medida"), &B612R11, vals[i] > 0.1f ? C_GREEN : C_GREY, AL_CENTER);
  }
  box(x, y + h - 34, w, 30, C_PANEL, C_PANEL, 6);
  kv(x + 10, y + h - 14, w / 2 - 30, "Consumo", T.mahUsed >= 0 ? num(T.mahUsed, 0, " mAh") : "--");
  kv(x + w / 2 + 10, y + h - 14, w / 2 - 20, "Carga (tensión)", battPct() >= 0 ? num(battPct(), 0, " %") : "--", C_GREEN);
}

// ------------------------------------------------------------------ NAV
static void drawNAV(int16_t x, int16_t y, int16_t w, int16_t h) {
  const bool q = isQuad();
  int16_t cw = (w - 6) / 2;
  char b[32];
  box(x, y, cw, 84, C_PANEL, C_PANEL, 6);
  text(x + 8, y + 16, "GPS", &B612B11, C_CYAN);
  const char *fix = T.fixType >= 6 ? "RTK" : T.fixType >= 3 ? "3D" : T.fixType == 2 ? "2D" : "SIN FIX";
  kv(x + 8, y + 34, cw - 16, "Fix", fix, T.fixType >= 3 ? C_GREEN : C_AMBER);
  snprintf(b, sizeof(b), "%u", T.sats); kv(x + 8, y + 52, cw - 16, "Satélites", b);
  kv(x + 8, y + 70, cw - 16, "HDOP", T.hdop < 50 ? num(T.hdop, 1) : "--", T.hdop < 1.5f ? C_GREEN : C_AMBER);

  box(x, y + 90, cw, 66, C_PANEL, C_PANEL, 6);
  if (q) {
    text(x + 8, y + 106, "VELOCIDAD", &B612B11, C_CYAN);
    kv(x + 8, y + 124, cw - 16, "Fuente", "GPS");
    kv(x + 8, y + 142, cw - 16, "Suelo", num(T.groundspeed, 1, " m/s"), C_GREEN);
  } else {
    text(x + 8, y + 106, "PITOT", &B612B11, C_CYAN);
    const uint32_t DP = MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE;
    bool present = T.sensorsPresent & DP, healthy = T.sensorsHealth & DP;
    kv(x + 8, y + 124, cw - 16, "Sensor", !present ? "no detectado" : (healthy ? "OK" : "FALLO"), healthy ? C_GREEN : C_RED);
    kv(x + 8, y + 142, cw - 16, "Velocidad aire", num(T.airspeed, 1, " m/s"));
  }

  int16_t rx = x + cw + 6;
  box(rx, y, cw, h, C_PANEL, C_PANEL, 6);
  text(rx + 8, y + 16, "EKF · VARIANZAS", &B612B11, C_CYAN);
  const char *en[] = {"Velocidad", "Pos. horiz.", "Pos. vert.", "Brújula"};
  float ev[] = {T.ekfVel, T.ekfPosH, T.ekfPosV, T.ekfCompass};
  for (int i = 0; i < 4; i++) {
    int16_t yy = y + 34 + i * 18;
    text(rx + 8, yy, en[i], &B612R11, C_LIGHT);
    bar(rx + 86, yy - 7, cw - 96, 6, fresh(T.tEkf) ? ev[i] : 0, sevColor(ev[i], 0.5f, 0.8f));
  }
  text(rx + 8, y + 124, "VIBRACIÓN m/s²", &B612B11, C_CYAN);
  const char *ax[] = {"X", "Y", "Z"};
  for (int i = 0; i < 3; i++) {
    int16_t yy = y + 144 + i * 18;
    text(rx + 8, yy, ax[i], &B612R11, C_LIGHT);
    bar(rx + 26, yy - 7, cw - 76, 6, T.vibe[i] / 60.0f, sevColor(T.vibe[i], 30, 60));
    text(rx + cw - 8, yy, fresh(T.tVibe) ? num(T.vibe[i], 1) : "--", &B612R11, sevColor(T.vibe[i], 30, 60), AL_RIGHT);
  }
}

// ------------------------------------------------------------------ LINK
static void drawLINK(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[4][16];
  int16_t cw = (w - 18) / 4;
  bool rr = fresh(T.tRadio, 5000);
  const bool cr = T.protocol == PR_CRSF;
  const char *labM[] = {"RSSI", "RSSI REMOTO", "RUIDO", "ERRORES"};
  const char *labC[] = {"LQ SUBIDA", "LQ BAJADA", "RSSI", "SNR"};
  const char **lab = cr ? labC : labM;
  if (cr) {
    snprintf(b[0], 16, "%u %%", T.lqUp);
    snprintf(b[1], 16, "%u %%", T.lqDown);
    snprintf(b[2], 16, "%d dBm", T.rssiDbm);
    snprintf(b[3], 16, "%d dB", T.snrUp);
  } else {
    snprintf(b[0], 16, "%d %%", T.rssi * 100 / 254);
    snprintf(b[1], 16, "%d %%", T.remrssi * 100 / 254);
    snprintf(b[2], 16, "%u", T.noise);
    snprintf(b[3], 16, "%u", T.rxErrors);
  }
  for (int i = 0; i < 4; i++) {
    int16_t cx = x + i * (cw + 6);
    box(cx, y, cw, 50, C_PANEL, C_PANEL, 6);
    text(cx + cw / 2, y + 16, lab[i], &B612R11, C_GREY, AL_CENTER);
    text(cx + cw / 2, y + 40, rr ? b[i] : "--", &B612B16, C_WHITE, AL_CENTER);
  }
  int16_t gy = y + 58, gh = h - 58 - 58;
  box(x, gy, w, gh, C_PANEL, C_PANEL, 6);
  text(x + 8, gy + 16, cr ? "TRAMAS CRSF POR SEGUNDO · 60 s" : "MENSAJES MAVLINK POR SEGUNDO · 60 s", &B612B11, C_CYAN);
  uint16_t mx = 10;
  for (int i = 0; i < 60; i++) mx = max(mx, T.rateHistory[i]);
  int16_t px0 = x + 8, py0 = gy + gh - 10, pw = w - 16, ph = gh - 36;
  if (cr) {
    // Qué tramas CRSF llegan: si solo llega «enlace», el dron no está mandando su telemetría
    char tl[96];
    snprintf(tl, sizeof(tl), "Enlace %lu · Batería %lu · Actitud %lu · Modo %lu · GPS %lu · Altura %lu",
             (unsigned long)T.crsfCount[0], (unsigned long)T.crsfCount[1], (unsigned long)T.crsfCount[2],
             (unsigned long)T.crsfCount[3], (unsigned long)T.crsfCount[4], (unsigned long)T.crsfCount[5]);
    text(x + 8, gy + 34, tl, &B612R11, C_LIGHT);
    if (T.crsfCount[0] > 20 && !T.crsfCount[1] && !T.crsfCount[2] && !T.crsfCount[3])
      text(x + 8, gy + 52, "Solo llega el enlace: activa la telemetría en Betaflight", &B612R11, C_AMBER);
  }
  float prevX = 0, prevY = 0;
  for (int i = 0; i < 60; i++) {
    uint16_t v = T.rateHistory[(T.rateIdx + i) % 60];
    float px = px0 + pw * i / 59.0f, py = py0 - ph * v / (float)mx;
    if (i) thickLine(prevX, prevY, px, py, C_GREEN, 2);
    prevX = px; prevY = py;
  }
  int16_t ky = y + h - 50;
  box(x, ky, w, 48, C_PANEL, C_PANEL, 6);
  char s[40];
  if (!telemetryPortOpen()) snprintf(s, sizeof(s), "PUERTO UDP 14550 CERRADO");
  else snprintf(s, sizeof(s), "%s · UDP 14550 · pantalla %s", T.sourceIp[0] ? T.sourceIp : "esperando", U.ip);
  kv(x + 8, ky + 18, w - 16, "Origen", s, !telemetryPortOpen() ? C_RED : (linkAlive() ? C_GREEN : C_AMBER));
  snprintf(s, sizeof(s), "%u/s · %lu %s · %lu paquetes UDP", T.msgsPerSec, (unsigned long)T.msgsTotal, cr ? "CRSF" : "MAVLink", (unsigned long)T.udpPackets);
  kv(x + 8, ky + 38, w - 16, "Recibido", s);
}

// ------------------------------------------------------------------ MANT
static void drawMANT(int16_t x, int16_t y, int16_t w, int16_t h) {
  const bool q = isQuad();
  int16_t cw = (w - 6) / 2;
  box(x, y, cw, h, C_PANEL, C_PANEL, 6);
  text(x + 8, y + 16, "PREVUELO", &B612B11, C_CYAN);
  char b[48];
  struct Chk { const char *t; bool ok; } chk[7];
  int n = 0;
  float perCell = cellV();
  snprintf(b, sizeof(b), "Batería ≥ 3,7 V/celda (%s)", num(perCell, 2));
  chk[n++] = {b, fresh(T.tSys, 5000) && perCell >= 3.7f};
  chk[n++] = {"GPS 3D · HDOP < 1,5", T.fixType >= 3 && T.hdop < 1.5f};
  chk[n++] = {"EKF OK", fresh(T.tEkf) && T.ekfVel < 0.5f && T.ekfPosH < 0.5f && T.ekfPosV < 0.5f};
  chk[n++] = {"Brújula OK", fresh(T.tEkf) && T.ekfCompass < 0.5f};
  chk[n++] = {"Comprobaciones de armado OK", (T.sensorsHealth & MAV_SYS_STATUS_PREARM_CHECK) != 0};
  chk[n++] = {"Viento < 25 km/h", fresh(T.tWind, 10000) && T.windSpeed * 3.6f < 25};
  chk[n++] = {"Vibración < 30 m/s²", fresh(T.tVibe) && max(T.vibe[0], max(T.vibe[1], T.vibe[2])) < 30};
  int ok = 0;
  for (int i = 0; i < n; i++) {
    int16_t yy = y + 36 + i * 19;
    text(x + 8, yy, chk[i].ok ? "+" : "o", &B612B13, chk[i].ok ? C_GREEN : C_AMBER);
    text(x + 24, yy, chk[i].t, &B612R11, chk[i].ok ? C_WHITE : C_AMBER);
    ok += chk[i].ok;
  }
  const char *man[2] = {q ? "Sentido de giro de motores" : "Tapón del pitot retirado", q ? "Hélices bien apretadas" : "Hélices y tornillería"};
  for (int i = 0; i < 2; i++) {
    int16_t yy = y + 36 + (n + i) * 19;
    text(x + 8, yy, U.manual[i] ? "+" : "o", &B612B13, U.manual[i] ? C_GREEN : C_AMBER);
    text(x + 24, yy, man[i], &B612R11, U.manual[i] ? C_WHITE : C_AMBER);
    addHit(x, yy - 15, cw, 19, H_MAN0 + i);
    ok += U.manual[i];
  }
  snprintf(b, sizeof(b), "%d / %d", ok, n + 2);
  text(x + cw - 8, y + 16, b, &B612B11, ok == n + 2 ? C_GREEN : C_AMBER, AL_RIGHT);
  text(x + 8, y + h - 10, "Toca las manuales para confirmarlas", &B612R11, C_GREY);

  int16_t rx = x + cw + 6;
  box(rx, y, cw, 110, C_PANEL, C_PANEL, 6);
  text(rx + 8, y + 16, "LIBRO DE VUELO", &B612B11, C_CYAN);
  for (int i = 0; i < 3; i++) {
    snprintf(b, sizeof(b), "Vuelo -%d", i + 1);
    kv(rx + 8, y + 36 + i * 18, cw - 16, b, FL.last[i] ? mmss(FL.last[i]) : "--");
  }
  snprintf(b, sizeof(b), "%lu h %02lu min", (unsigned long)(FL.totalSec / 3600), (unsigned long)((FL.totalSec / 60) % 60));
  kv(rx + 8, y + 98, cw - 16, "Total", b, C_GREEN);
  box(rx, y + 116, cw, h - 116, C_PANEL, C_PANEL, 6);
  text(rx + 8, y + 132, "CAJA NEGRA", &B612B11, C_CYAN);
  text(rx + 8, y + 152, "Descarga de logs .bin:", &B612R11, C_LIGHT);
  text(rx + 8, y + 170, "llegará en la próxima versión", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ AJUST
static void ajRow(int16_t x, int16_t y, int16_t w, const char *k, const char *v, uint16_t vc, uint8_t hit) {
  box(x, y, w, 36, C_PANEL, C_PANEL, 6);
  text(x + 10, y + 23, k, &B612R13, C_WHITE);
  if (hit) {
    int16_t vw = textW(v, &B612B11) + 20;
    box(x + w - vw - 8, y + 5, vw, 26, C_CYAN, C_CYAN, 4);
    text(x + w - vw / 2 - 8, y + 23, v, &B612B11, C_BG, AL_CENTER);
    addHit(x, y, w, 36, hit);
  } else {
    text(x + w - 10, y + 23, v, &B612R13, vc, AL_RIGHT);
  }
}

static void drawAJUST(int16_t x, int16_t y, int16_t w, int16_t h) {
  const char *ac = S.acOverride == 1 ? "STALLION VTOL" : S.acOverride == 2 ? "DRON 4 MOTORES" : "AUTOMÁTICA";
  ajRow(x, y, w, "Aeronave", ac, 0, H_AJ_AIRCRAFT);
  ajRow(x, y + 42, w, "PFD fijo al arrancar", S.pinned ? "SÍ" : "NO", 0, H_AJ_PIN);
  char b[24];
  if (S.cells) snprintf(b, sizeof(b), "%dS", S.cells); else snprintf(b, sizeof(b), "AUTO (%dS)", cellCount());
  ajRow(x, y + 84, w, "Celdas de la batería", b, 0, H_AJ_CELLS);
  ajRow(x, y + 126, w, "Red WiFi", "CAMBIAR", 0, H_AJ_WIFI);
  ajRow(x, y + 168, w, "Conectado a", U.wifiConnected ? U.ssid : "--", U.wifiConnected ? C_GREEN : C_AMBER, 0);
  snprintf(b, sizeof(b), "%s", U.ip[0] ? U.ip : "--");
  ajRow(x, y + 210, w, "IP de la pantalla · UDP 14550", b, C_LIGHT, 0);
  snprintf(b, sizeof(b), "%u mAh", S.packMah);
  ajRow(x, y + 252, w, "Capacidad de la batería", b, 0, H_AJ_PACK);
  text(x + 4, y + h - 6, "AIRLAB Cockpit " FW_VERSION " · Waveshare ESP32-S3 7\"", &B612R11, C_GREY);
}



// ------------------------------------------------------------------ tráfico ADS-B
// Con saltos a la zona WiFi cada 5 min, el tráfico se da por bueno hasta 10 min (se muestra la edad)
static bool trafficFresh() { return TR.tFetch && millis() - TR.tFetch < 10 * 60000UL; }
static uint32_t trafficAgeMin() { return (millis() - TR.tFetch) / 60000UL; }
// Punto de referencia: el dron con GPS, si no la casa, si no Osuna
static void refPoint(double &lat, double &lon) {
  if (T.fixType >= 3 && fresh(T.tPos) && !(T.lat == 0 && T.lon == 0)) { lat = T.lat * 1e-7; lon = T.lon * 1e-7; }
  else if (T.hasHome) { lat = T.homeLat * 1e-7; lon = T.homeLon * 1e-7; }
  else { lat = mapCenterLat(); lon = mapCenterLon(); }
}
static float distKm(double la1, double lo1, double la2, double lo2) {
  const double dy = (la2 - la1) * 111.32, dx = (lo2 - lo1) * 111.32 * cos(la1 * M_PI / 180.0);
  return (float)sqrt(dx * dx + dy * dy);
}
// Avión más cercano en el aire por debajo de 1500 m (los que pueden cruzarse con un dron)
static int nearestLowTraffic(float &km) {
  if (!trafficFresh()) return -1;
  double la, lo; refPoint(la, lo);
  int best = -1; km = 1e9;
  for (uint8_t i = 0; i < TR.n; i++) {
    const Plane &p = TR.p[i];
    if (p.altM < 0 || p.altM > 1500) continue;
    float d = distKm(la, lo, p.lat, p.lon);
    if (d < km) { km = d; best = i; }
  }
  return best;
}
// ------------------------------------------------------------------ MAPA
// Zonas de zoom que se pueden elegir (las del mapa grabado, o 12–17 si no hay mapa)
static uint8_t mapZoomMinUi() { return mapTileCount() ? mapZoomMin() : 12; }
static uint8_t mapZoomMaxUi() { return mapTileCount() ? mapZoomMax() : 17; }

// Estela: últimas posiciones GPS (cada 3 m como mínimo)
static const uint16_t TRAIL_N = 400;
static int32_t trLat[TRAIL_N], trLon[TRAIL_N];
static uint16_t trCount = 0, trHead = 0;
static void trailUpdate() {
  if (T.fixType < 3 || !fresh(T.tPos) || (T.lat == 0 && T.lon == 0)) return;
  if (trCount) {
    uint16_t last = (trHead + TRAIL_N - 1) % TRAIL_N;
    float dy = (T.lat - trLat[last]) * 0.0111f;
    float dx = (T.lon - trLon[last]) * 0.0111f * cosf(T.lat * 1e-7f * DEG_TO_RAD);
    if (dx * dx + dy * dy < 9.0f) return;
  }
  trLat[trHead] = T.lat; trLon[trHead] = T.lon;
  trHead = (trHead + 1) % TRAIL_N;
  if (trCount < TRAIL_N) trCount++;
}

static void mapButton(int16_t x, int16_t y, int16_t w, int16_t h, const char *label, uint8_t id, bool on = false) {
  box(x, y, w, h, on ? C_CYAN : rgb(0x0a, 0x0d, 0x12), on ? C_CYAN : C_LIGHT, 5);
  text(x + w / 2, y + h / 2 + 6, label, &B612B16, on ? C_BG : C_WHITE, AL_CENTER);
  addHit(x - 4, y - 4, w + 8, h + 8, id);
}

// Etiqueta con fondo oscuro para que se lea sobre la foto aérea
static void mapLabel(int16_t x, int16_t y, const char *s, const GFXfont *f, uint16_t c, Align al = AL_LEFT) {
  int16_t tw = textW(s, f);
  int16_t bx = al == AL_RIGHT ? x - tw - 5 : (al == AL_CENTER ? x - tw / 2 - 5 : x - 5);
  gfx->fillRoundRect(bx, y - 14, tw + 10, 19, 4, rgb(0x06, 0x09, 0x0d));
  text(x, y, s, f, c, al);
}

static void drawMAP(int16_t x, int16_t y, int16_t w, int16_t h) {
  const bool gps = T.fixType >= 3 && fresh(T.tPos) && !(T.lat == 0 && T.lon == 0);
  const double lat = gps ? T.lat * 1e-7 : mapCenterLat();
  const double lon = gps ? T.lon * 1e-7 : mapCenterLon();
  if (S.mapZoom < mapZoomMinUi()) S.mapZoom = mapZoomMinUi();
  if (S.mapZoom > mapZoomMaxUi()) S.mapZoom = mapZoomMaxUi();
  if (!mapHasLayer(S.mapLayer) && mapHasLayer(S.mapLayer ^ 1)) S.mapLayer ^= 1;
  const uint8_t z = S.mapZoom;

  const uint16_t missing = mapDraw(gfx->getFramebuffer(), SCREEN_W, x, y, w, h, lat, lon, z, S.mapLayer);

  double cx, cy;
  mapProject(lat, lon, z, cx, cy);
  auto toScreen = [&](int32_t la, int32_t lo, float &sx, float &sy) {
    double px, py;
    mapProject(la * 1e-7, lo * 1e-7, z, px, py);
    sx = x + w / 2 + (float)(px - cx);
    sy = y + h / 2 + (float)(py - cy);
  };
  auto inside = [&](float sx, float sy) { return sx >= x + 2 && sx < x + w - 2 && sy >= y + 2 && sy < y + h - 2; };

  // Estela
  if (trCount > 1) {
    float px = 0, py = 0;
    for (uint16_t i = 0; i < trCount; i++) {
      uint16_t k = (trHead + TRAIL_N - trCount + i) % TRAIL_N;
      float sx, sy;
      toScreen(trLat[k], trLon[k], sx, sy);
      if (i && inside(sx, sy) && inside(px, py)) thickLine(px, py, sx, sy, C_MAGENTA, 2);
      px = sx; py = sy;
    }
  }
  // Casa
  if (T.hasHome) {
    float hx, hy;
    toScreen(T.homeLat, T.homeLon, hx, hy);
    if (inside(hx, hy)) {
      gfx->fillCircle(hx, hy, 10, rgb(0x06, 0x09, 0x0d));
      gfx->drawCircle(hx, hy, 10, C_CYAN);
      text(hx, hy + 5, "H", &B612B13, C_CYAN, AL_CENTER);
    }
  }
  // Tráfico ADS-B: avión cian (ámbar si va bajo) con indicativo y altitud
  if (trafficFresh()) {
    for (uint8_t i = 0; i < TR.n; i++) {
      const Plane &p = TR.p[i];
      float sx, sy;
      toScreen((int32_t)(p.lat * 1e7), (int32_t)(p.lon * 1e7), sx, sy);
      if (!inside(sx, sy)) continue;
      const bool low = p.altM >= 0 && p.altM <= 1500;
      const uint16_t pc = p.altM < 0 ? C_GREY : (low ? C_AMBER : C_CYAN);
      float a = p.track * DEG_TO_RAD, s = sinf(a), c = cosf(a);
      auto rp = [&](float px, float py, int16_t &ox, int16_t &oy) { ox = sx + px * c - py * s; oy = sy + px * s + py * c; };
      int16_t x0, y0, x1, y1, x2, y2, x3, y3, x4, y4;
      rp(0, -10, x0, y0); rp(0, 8, x1, y1); rp(-9, 1, x2, y2); rp(9, 1, x3, y3); rp(-4, 8, x4, y4);
      thickLine(x0, y0, x1, y1, pc, 3);
      thickLine(x2, y2, x3, y3, pc, 3);
      int16_t x5, y5; rp(4, 8, x5, y5);
      thickLine(x4, y4, x5, y5, pc, 2);
      char lb[24];
      if (p.altM < 0) snprintf(lb, sizeof(lb), "%s TIERRA", p.name);
      else snprintf(lb, sizeof(lb), "%s %dm", p.name, (int)p.altM);
      // Etiqueta a la derecha del avión, o a la izquierda si se saldría del mapa
      if (sx + 22 + textW(lb, &B612R11) < x + w - 60) mapLabel(sx + 12, sy - 6, lb, &B612R11, pc);
      else mapLabel(sx - 12, sy - 6, lb, &B612R11, pc, AL_RIGHT);
    }
  }

  // Aeronave: flecha con el rumbo (el del GPS si avanza; si no, el de la controladora)
  const int16_t ax = x + w / 2, ay = y + h / 2;
  if (gps) {
    float hdg = (T.groundspeed > 2.0f) ? T.cog : (float)T.heading;
    float a = hdg * DEG_TO_RAD, s = sinf(a), c = cosf(a);
    auto rot = [&](float px, float py, int16_t &ox, int16_t &oy) { ox = ax + px * c - py * s; oy = ay + px * s + py * c; };
    int16_t x0, y0, x1, y1, x2, y2, x3, y3;
    rot(0, -16, x0, y0); rot(-11, 11, x1, y1); rot(0, 5, x2, y2); rot(11, 11, x3, y3);
    gfx->fillTriangle(x0, y0, x1, y1, x2, y2, C_YELLOW);
    gfx->fillTriangle(x0, y0, x2, y2, x3, y3, C_YELLOW);
    thickLine(x0, y0, x1, y1, C_BLACK, 1); thickLine(x0, y0, x3, y3, C_BLACK, 1);
  } else {
    // Sin GPS: cruz en el centro de Osuna
    gfx->drawFastHLine(ax - 10, ay, 21, C_AMBER);
    gfx->drawFastVLine(ax, ay - 10, 21, C_AMBER);
    gfx->drawCircle(ax, ay, 6, C_AMBER);
  }

  // Barra de escala (1-2-5 x 10^n metros, de 60 a 150 px)
  {
    const double mpp = mapMetersPerPixel(lat, z);
    const float steps[] = {10, 20, 50, 100, 200, 500, 1000, 2000, 5000};
    float m = steps[0];
    for (float s : steps) if (s / mpp <= 140) m = s;
    int16_t bw = (int16_t)(m / mpp);
    int16_t sx = x + 10, sy = y + h - 30;
    gfx->fillRoundRect(sx - 5, sy - 16, bw + 10, 26, 4, rgb(0x06, 0x09, 0x0d));
    gfx->fillRect(sx, sy + 2, bw, 3, C_WHITE);
    gfx->drawFastVLine(sx, sy - 2, 8, C_WHITE);
    gfx->drawFastVLine(sx + bw - 1, sy - 2, 8, C_WHITE);
    char b[16];
    if (m >= 1000) snprintf(b, sizeof(b), "%d km", (int)(m / 1000)); else snprintf(b, sizeof(b), "%d m", (int)m);
    text(sx + bw / 2, sy - 3, b, &B612R11, C_WHITE, AL_CENTER);
  }
  // Atribución obligatoria de la licencia CC BY 4.0 del IGN
  mapLabel(x + w - 8, y + h - 8, S.mapLayer ? "CC BY 4.0 ign.es · MTN" : "CC BY 4.0 ign.es · PNOA", &B612R11, C_LIGHT, AL_RIGHT);

  // Estado arriba a la izquierda
  char b[48];
  if (!mapTileCount()) mapLabel(x + 10, y + 20, "SIN MAPA · reinstala desde la web", &B612B11, C_RED);
  else if (!gps) mapLabel(x + 10, y + 20, "SIN GPS · centrado en Osuna", &B612B11, C_AMBER);
  else if (missing) mapLabel(x + 10, y + 20, "FUERA DE LA ZONA DEL MAPA", &B612B11, C_AMBER);
  else {
    snprintf(b, sizeof(b), "%.5f  %.5f", lat, lon);
    mapLabel(x + 10, y + 20, b, &B612R11, C_GREEN);
  }
  int16_t ly = y + 42;
  if (gps && T.hasHome) {
    snprintf(b, sizeof(b), "CASA %s", num(T.homeDist, 0, " m"));
    mapLabel(x + 10, ly, b, &B612R11, C_CYAN);
    ly += 22;
  }
  if (trafficFresh() && trafficAgeMin() == 0) snprintf(b, sizeof(b), "ADS-B: %d aviones", TR.n);
  else if (trafficFresh()) snprintf(b, sizeof(b), "ADS-B: %d aviones · hace %lu min", TR.n, (unsigned long)trafficAgeMin());
  else snprintf(b, sizeof(b), "ADS-B: %s", TR.tTry ? (TR.error[0] ? TR.error : "buscando...") : "sin internet");
  mapLabel(x + 10, ly, b, &B612R11, trafficFresh() ? C_CYAN : C_GREY);

  // Botones: zoom y capa
  const int16_t bx = x + w - 52;
  mapButton(bx, y + 10, 42, 38, "+", H_MAP_ZIN);
  mapButton(bx, y + 56, 42, 38, "-", H_MAP_ZOUT);
  snprintf(b, sizeof(b), "Z%d", z);
  mapLabel(bx + 21, y + 118, b, &B612R11, C_LIGHT, AL_CENTER);
  mapButton(bx - 20, y + 134, 62, 32, S.mapLayer ? "TOPO" : "ORTO", H_MAP_LAYER);
}


// ------------------------------------------------------------------ METEO
static const char *cardinal(float deg) {
  static const char *n[] = {"N", "NE", "E", "SE", "S", "SO", "O", "NO"};
  return n[((int)roundf(deg / 45.0f) % 8 + 8) % 8];
}

static void drawMETEO(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[64], s[64];
  if (!W.ok) {
    text(x + 4, y + 24, "SIN DATOS DE METEO", &B612B16, C_AMBER);
    const char *l[] = {
      "La pantalla descarga el tiempo y el tráfico ADS-B",
      "saltando unos segundos a la zona WiFi del móvil",
      "(solo con el dron desarmado, cada 5 minutos).",
      "1. Activa la zona WiFi del móvil (iPhone: abre",
      "   Ajustes › Punto de acceso personal).",
      "2. AJUST › Red WiFi › CAMBIAR › rellena «Zona WiFi del móvil»."};
    for (int i = 0; i < 6; i++) text(x + 4, y + 56 + i * 20, l[i], &B612R11, C_LIGHT);
    snprintf(b, sizeof(b), "Último intento: %s", S.hsSsid[0] ? (U.hopResult[0] ? U.hopResult : "todavía no") : "sin zona WiFi configurada");
    text(x + 4, y + h - 12, b, &B612R11, C_GREY);
    if (S.hsSsid[0]) {
      box(x + w - 150, y + h - 52, 146, 40, C_KEY, C_CYAN, 5);
      text(x + w - 77, y + h - 26, "ACTUALIZAR", &B612B13, C_CYAN, AL_CENTER);
      addHit(x + w - 150, y + h - 52, 146, 40, H_METEO_HOP);
    }
    return;
  }
  // Rosa del viento: la flecha apunta hacia donde sopla
  const int16_t rr = min<int16_t>(58, (h - 110) / 2);
  const int16_t rcx = x + rr + 14, rcy = y + rr + 18;
  gfx->drawCircle(rcx, rcy, rr, C_BORDER);
  gfx->drawCircle(rcx, rcy, rr - 1, C_BORDER);
  for (int i = 0; i < 4; i++) {
    const char *nm[] = {"N", "E", "S", "O"};
    float a = i * 90 * DEG_TO_RAD;
    text(rcx + sinf(a) * (rr + 9), rcy - cosf(a) * (rr + 9) + 5, nm[i], &B612R11, i == 0 ? C_WHITE : C_GREY, AL_CENTER);
  }
  {
    float a = (W.windDir + 180) * DEG_TO_RAD, sa = sinf(a), ca = cosf(a);
    float tx = rcx + sa * (rr - 8), ty = rcy - ca * (rr - 8), fx = rcx - sa * (rr - 8), fy = rcy + ca * (rr - 8);
    thickLine(fx, fy, tx, ty, C_CYAN, 3);
    float pa = a + 2.6f, pb = a - 2.6f;
    gfx->fillTriangle(tx, ty, tx + sinf(pa) * 14, ty - cosf(pa) * 14, tx + sinf(pb) * 14, ty - cosf(pb) * 14, C_CYAN);
  }
  gfx->fillCircle(rcx, rcy, 24, C_BLACK);
  snprintf(b, sizeof(b), "%.0f", W.wind);
  text(rcx, rcy + 7, b, &B612B20, C_WHITE, AL_CENTER);
  text(rcx, rcy + 20, "km/h", &B612R11, C_GREY, AL_CENTER);
  int16_t ty0 = rcy + rr + 36;
  snprintf(b, sizeof(b), "De %s · %03.0f°", cardinal(W.windDir), W.windDir);
  text(x + 4, ty0, b, &B612B13, C_CYAN);
  snprintf(b, sizeof(b), "%.0f km/h", W.gust);
  kv(x + 4, ty0 + 20, 2 * rr + 20, "Rachas", b, W.gust >= 40 ? C_RED : (W.gust >= 25 ? C_AMBER : C_GREEN));
  snprintf(b, sizeof(b), "%.0f km/h", W.wind80);
  kv(x + 4, ty0 + 38, 2 * rr + 20, "A 80 m", b, C_WHITE);

  // Tarjetas
  const int16_t cx = x + 2 * rr + 40, cw2 = (x + w - cx - 6) / 2, chh = 62;
  card(cx, y, cw2, chh, "TIEMPO", weatherText(W.code), C_WHITE);
  snprintf(b, sizeof(b), "%.0f °C", W.temp); snprintf(s, sizeof(s), "Humedad %.0f %%", W.humidity);
  card(cx + cw2 + 6, y, cw2, chh, "TEMPERATURA", b, C_WHITE, s);
  snprintf(b, sizeof(b), "%.1f mm", W.precip); snprintf(s, sizeof(s), "Prob. 3 h: %d %%", W.precipProbMax3h);
  card(cx, y + chh + 6, cw2, chh, "LLUVIA AHORA", b, W.precip > 0.1f ? C_AMBER : C_GREEN, s);
  snprintf(b, sizeof(b), "%.0f km/h", W.gustMax3h);
  card(cx + cw2 + 6, y + chh + 6, cw2, chh, "RACHA MÁX. 3 H", b, W.gustMax3h >= 40 ? C_RED : (W.gustMax3h >= 25 ? C_AMBER : C_GREEN));
  snprintf(b, sizeof(b), "%.0f hPa", W.pressure); snprintf(s, sizeof(s), "Nubes %.0f %%", W.cloud);
  card(cx, y + 2 * (chh + 6), cw2, chh, "PRESIÓN", b, C_WHITE, s);
  uint32_t ago = (millis() - W.tFetch) / 60000;
  snprintf(b, sizeof(b), ago ? "hace %lu min" : "ahora", (unsigned long)ago);
  card(cx + cw2 + 6, y + 2 * (chh + 6), cw2, chh, "ACTUALIZADO", b, ago > 30 ? C_AMBER : C_WHITE,
       S.hsSsid[0] ? "toca para actualizar" : (W.atDrone ? "en el dron" : (T.hasHome ? "en casa" : "en Osuna")));
  if (S.hsSsid[0]) addHit(cx + cw2 + 6, y + 2 * (chh + 6), cw2, chh, H_METEO_HOP);

  // Veredicto orientativo
  const float g = max(W.gust, W.gustMax3h);
  const char *v; uint16_t vc;
  if (W.code >= 95) { v = "TORMENTA · NO VOLAR"; vc = C_RED; }
  else if (g >= 40) { v = "VIENTO FUERTE · NO RECOMENDABLE"; vc = C_RED; }
  else if (g >= 25) { v = "PRECAUCIÓN · RACHAS"; vc = C_AMBER; }
  else if (W.precip > 0.1f || (W.code >= 51 && W.code <= 82)) { v = "LLUVIA · PROTEGE LA ELECTRÓNICA"; vc = C_AMBER; }
  else { v = "BUENAS CONDICIONES"; vc = C_GREEN; }
  const int16_t vy = y + h - 30;
  box(x, vy, w, 28, C_PANEL, vc, 5);
  text(x + 10, vy + 19, v, &B612B13, vc);
  text(x + w - 10, vy + 19, "orientativo", &B612R11, C_GREY, AL_RIGHT);
}

#include "ui_extra.inc"

// ------------------------------------------------------------------ pantalla de sistemas
static const char *pageTitle[] = {"ND · NAVEGACIÓN", "MAPA · POSICIÓN", "METEO · TIEMPO", "ENG · MOTORES", "ELEC · ELÉCTRICO", "NAV · SENSORES", "LINK · ENLACE", "MANT · MANTENIMIENTO", "AJUSTES"};
static const char *pageKey[] = {"ND", "MAPA", "METEO", "ENG", "ELEC", "NAV", "LINK", "MANT", "AJUST"};

static void drawSD(int16_t x, int16_t y, int16_t w, int16_t h) {
  if (U.menuOpen) { drawMenu(x, y, w, h); return; }
  if (U.xpage == XP_RESCUE || U.xpage == XP_OBS) {
    box(x, y, w, h, C_BLACK, C_BORDER, 6);
    if (U.xpage == XP_RESCUE) drawRESCUE(x, y, w, h); else drawOBS(x, y, w, h);
    return;
  }
  const char *title = U.xpage ? xTitle(U.xpage) : pageTitle[U.page];
  box(x, y, w, h, C_BLACK, C_BORDER, 6);
  text(x + 10, y + 18, title, &B612B13, C_CYAN);
  int16_t tw = textW(title, &B612B13);
  gfx->drawFastHLine(x + 10, y + 21, tw, C_CYAN);
  gfx->drawFastHLine(x + 1, y + 26, w - 2, C_BORDER);
  int16_t cx = x + 8, cy = y + 34, cw = w - 16, ch = h - 42;
  if (U.xpage == XP_RACE) { drawRACE(cx, cy, cw, ch); return; }
  if (U.xpage) { drawX(cx, cy, cw, ch); return; }
  switch (U.page) {
    case PG_ND: drawND(cx, cy, cw, ch); break;
    case PG_MAP: drawMAP(x + 1, y + 27, w - 2, h - 28); break;
    case PG_METEO: drawMETEO(cx, cy, cw, ch); break;
    case PG_ENG: drawENG(cx, cy, cw, ch); break;
    case PG_ELEC: drawELEC(cx, cy, cw, ch); break;
    case PG_NAV: drawNAV(cx, cy, cw, ch); break;
    case PG_LINK: drawLINK(cx, cy, cw, ch); break;
    case PG_MANT: drawMANT(cx, cy, cw, ch); break;
    case PG_AJUST: drawAJUST(cx, cy, cw, ch); break;
    default: break;
  }
}

static void drawMemo() {
  gfx->fillRect(0, 400, SCREEN_W, 30, C_BAR);
  gfx->drawFastHLine(0, 400, SCREEN_W, C_BORDER);
  text(12, 420, "MEMO", &B612B13, C_CYAN);
  const char *msg;
  uint16_t col;
  char b[80];
  float tkm = 0;
  int ti = -1;
  if (U.hopping) { msg = "DESCARGANDO METEO Y TRÁFICO (zona WiFi del móvil)..."; col = C_CYAN; }
  else if (!U.wifiConnected) { msg = "SIN WIFI · AJUST › Red WiFi para conectar"; col = C_RED; }
  else if (!linkAlive()) {
    if (fresh(T.tUdp)) snprintf(b, sizeof(b), "Llegan datos UDP pero no son MAVLink ni CRSF");
    else snprintf(b, sizeof(b), "SIN TELEMETRÍA · WiFi: %s · ¿es la red del Backpack?", U.ssid);
    msg = b; col = C_RED;
  }
  else if (fresh(T.tText, 15000)) {
    snprintf(b, sizeof(b), "%s", T.text);
    msg = b;
    col = T.textSeverity <= 3 ? C_RED : (T.textSeverity == 4 ? C_AMBER : C_LIGHT);
  } else if (battPctSmart() >= 0 && battPctSmart() < 25) { msg = "BATERÍA BAJA"; col = C_AMBER; }
  else if (trafficAgeMin() < 3 && (ti = nearestLowTraffic(tkm)) >= 0 && tkm < 5.0f) {
    snprintf(b, sizeof(b), "TRÁFICO: %s a %.1f km · %d m", TR.p[ti].name, tkm, (int)TR.p[ti].altM);
    msg = b; col = (tkm < 2.0f && TR.p[ti].altM < 800) ? C_RED : C_AMBER;
  }
  else if (W.ok && millis() - W.tFetch < 30 * 60000UL && max(W.gust, W.gustMax3h) >= 30) {
    snprintf(b, sizeof(b), "RACHAS DE %.0f km/h (METEO)", max(W.gust, W.gustMax3h));
    msg = b; col = max(W.gust, W.gustMax3h) >= 40 ? C_RED : C_AMBER;
  }
  else if (T.fixType < 3) { msg = "SIN FIX GPS 3D"; col = C_AMBER; }
  else { msg = "GPS 3D · EKF OK · ENLACE OK"; col = C_GREEN; }
  text(76, 420, msg, &B612R13, col);
}

static void drawKeys() {
  gfx->fillRect(0, 430, SCREEN_W, 50, rgb(0x0a, 0x0d, 0x12));
  const int nk = PG_COUNT + 1;
  const int16_t step = SCREEN_W / nk;
  for (int i = 0; i < nk; i++) {
    int16_t kx = i * step + 2, ky = 432, kw = step - 4, kh = 46;
    if (i == 0) {
      box(kx, ky, kw, kh, S.pinned ? C_YELLOW : rgb(0x0a, 0x0d, 0x12), C_YELLOW, 4);
      text(kx + kw / 2, ky + 29, "PFD", &B612B13, S.pinned ? C_BG : C_YELLOW, AL_CENTER);
      addHit(i * step, 430, step, 50, H_PIN);
    } else {
      bool on = !U.menuOpen && U.xpage == XP_NONE && U.page == i - 1;
      box(kx, ky, kw, kh, on ? C_CYAN : C_KEY, on ? C_CYAN : rgb(0x2a, 0x35, 0x42), 4);
      text(kx + kw / 2, ky + 29, pageKey[i - 1], &B612B13, on ? C_BG : C_LIGHT, AL_CENTER);
      addHit(i * step, 430, step, 50, H_KEY0 + i - 1);
    }
  }
}

// ------------------------------------------------------------------ selección de aeronave
static void drawSelect() {
  gfx->fillRect(0, 35, SCREEN_W, SCREEN_H - 35, C_BG);
  text(16, 66, "SELECCIONA LA AERONAVE", &B612B20, C_WHITE);
  text(330, 66, "Las páginas, modos y avisos se adaptan a cada una", &B612R11, C_GREY);
  VehicleKind k = activeKind();
  for (int c = 0; c < 2; c++) {
    int16_t x = 16 + c * 390, y = 82, w = 378, h = 290;
    bool on = (c == 0 && k == VK_VTOL) || (c == 1 && k == VK_QUAD);
    box(x, y, w, h, C_PANEL, on ? C_CYAN : C_BORDER, 10);
    if (on) box(x + 1, y + 1, w - 2, h - 2, C_PANEL, C_CYAN, 10);
    text(x + 14, y + 22, c == 0 ? "ARDUPLANE · QUADPLANE" : "ARDUCOPTER", &B612R11, C_GREY);
    if (on) text(x + w - 14, y + 22, "ACTIVA", &B612B11, C_CYAN, AL_RIGHT);
    float cx = x + w / 2, cy = y + 110;
    if (c == 0) {
      // ala, fuselaje y cola en planta; 2 motores basculantes + 1 trasero
      gfx->drawRect(cx - 150, cy - 18, 300, 22, C_LIGHT);
      gfx->drawRect(cx - 7, cy - 70, 14, 130, C_LIGHT);
      gfx->drawLine(cx, cy + 60, cx, cy + 82, C_LIGHT);
      gfx->drawLine(cx - 28, cy + 92, cx, cy + 80, C_LIGHT); gfx->drawLine(cx + 28, cy + 92, cx, cy + 80, C_LIGHT);
      float mx[3] = {cx - 80, cx + 80, cx}, my[3] = {cy - 28, cy - 28, cy + 80};
      for (int i = 0; i < 3; i++) { gfx->drawCircle(mx[i], my[i], i < 2 ? 26 : 18, C_CYAN); gfx->fillCircle(mx[i], my[i], 5, C_CYAN); }
      text(x + 14, y + 222, "Stallion VTOL", &B612B20, C_WHITE);
      text(x + 14, y + 246, "Tilt-rotor · 3 motores (2 basculantes + 1 trasero)", &B612R11, C_LIGHT);
      text(x + 14, y + 266, "Páginas con pitot y modos VTOL / avión", &B612R11, C_GREY);
    } else {
      thickLine(cx - 60, cy - 60, cx + 60, cy + 60, C_LIGHT, 4);
      thickLine(cx + 60, cy - 60, cx - 60, cy + 60, C_LIGHT, 4);
      gfx->fillRoundRect(cx - 16, cy - 22, 32, 44, 5, C_PANEL);
      gfx->drawRoundRect(cx - 16, cy - 22, 32, 44, 5, C_LIGHT);
      float mx[4] = {cx - 60, cx + 60, cx - 60, cx + 60}, my[4] = {cy - 60, cy - 60, cy + 60, cy + 60};
      for (int i = 0; i < 4; i++) { gfx->drawCircle(mx[i], my[i], 24, C_CYAN); gfx->fillCircle(mx[i], my[i], 5, C_CYAN); }
      gfx->fillTriangle(cx, cy - 36, cx - 6, cy - 28, cx + 6, cy - 28, C_YELLOW);
      text(x + 14, y + 222, "Dron de 4 motores", &B612B20, C_WHITE);
      text(x + 14, y + 246, "Cuadricóptero en X · 4 motores fijos", &B612R11, C_LIGHT);
      text(x + 14, y + 266, "Sin tilt ni pitot · velocidad por GPS", &B612R11, C_GREY);
    }
    addHit(x, y, w, h, c == 0 ? H_SEL_VTOL : H_SEL_QUAD);
  }
  // pie
  const char *det = T.protocol == PR_CRSF ? "dron con Betaflight (CRSF)" : T.detected == VK_QUAD ? "cuadricóptero" : T.detected == VK_VTOL ? "VTOL / avión" : "nada todavía";
  char b[64]; snprintf(b, sizeof(b), "Detectada por MAVLink: %s", det);
  box(16, 386, 330, 34, rgb(0x0f, 0x2a, 0x1a), rgb(0x0f, 0x2a, 0x1a), 6);
  text(28, 408, b, &B612R11, C_GREEN);
  box(356, 386, 170, 34, S.acOverride == 0 ? C_CYAN : C_KEY, C_CYAN, 6);
  text(441, 408, "AUTOMÁTICA", &B612B11, S.acOverride == 0 ? C_BG : C_CYAN, AL_CENTER);
  addHit(356, 380, 170, 46, H_SEL_AUTO);
  box(544, 380, 240, 46, C_CYAN, C_CYAN, 6);
  text(664, 409, "ENTRAR EN CABINA", &B612B13, C_BG, AL_CENTER);
  addHit(544, 376, 240, 54, H_SEL_ENTER);
  text(16, 456, "Toca una tarjeta para fijar la aeronave a mano, o AUTOMÁTICA para usar la que envía el avión.", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ pantalla de WiFi
static void drawWifi() {
  gfx->fillRect(0, 35, SCREEN_W, SCREEN_H - 35, C_BG);
  text(40, 100, "CONECTA LA PANTALLA", &B612B26, C_WHITE);
  text(40, 150, "1. Con el móvil, únete a la red WiFi", &B612R13, C_LIGHT);
  text(40, 186, "AIRLAB-Pantalla", &B612B26, C_CYAN);
  text(40, 230, "2. Se abre una página (si no, entra en 192.168.4.1).", &B612R13, C_LIGHT);
  text(40, 260, "3. Elige la red del Backpack (ExpressLRS TX Backpack...),", &B612R13, C_LIGHT);
  text(40, 284, "   clave expresslrs. Opcional, abajo: zona WiFi del móvil.", &B612R13, C_LIGHT);
  text(40, 320, "4. Guardar. Con la zona WiFi, descarga meteo y ADS-B en tierra.", &B612R13, C_LIGHT);
  text(40, 380, "En la TX15: ExpressLRS › Backpack › Telemetry › WiFi", &B612B13, C_AMBER);
  text(40, 440, "Para borrar las redes guardadas: mantén el dedo en la pantalla al encenderla.", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ render y toques
void uiRender(uint8_t mask) {
  trailUpdate();
  statsUpdate();
  if (U.screen != SC_CABINA) {
    // Selección y WiFi: pantalla completa, a poco ritmo
    nHits = 0;
    gfx->fillScreen(C_BG);
    curRegion = R_TOP; drawTopBar();
    curRegion = R_SD;
    if (U.screen == SC_WIFI) drawWifi(); else drawSelect();
    flushRect(0, 0, SCREEN_W, SCREEN_H);
    return;
  }
  const bool full = mask & R_FULL;
  if (full) {
    nHits = 0;
    gfx->fillScreen(C_BG);
    mask |= R_TOP | R_PFD | R_SD | R_BOTTOM;
  }
  if (mask & R_TOP) {
    curRegion = R_TOP; clearHits(R_TOP);
    drawTopBar();
    if (!full) flushRect(0, 0, SCREEN_W, 35);
  }
  const bool pin = S.pinned && !U.menuOpen && !xFull();
  if ((mask & R_PFD) && pin) {
    curRegion = R_PFD; clearHits(R_PFD);
    drawPFD(6, 40);
    if (!full) flushRect(6, 40, 360, 354);
  }
  if (mask & R_SD) {
    curRegion = R_SD; clearHits(R_SD);
    if (pin) { drawSD(372, 40, 422, 354); if (!full) flushRect(372, 40, 422, 354); }
    else { drawSD(6, 40, 788, 354); if (!full) flushRect(6, 40, 788, 354); }
  }
  if (mask & R_BOTTOM) {
    curRegion = R_BOTTOM; clearHits(R_BOTTOM);
    drawMemo();
    drawKeys();
    if (!full) flushRect(0, 400, SCREEN_W, 80);
  }
  if (full) flushRect(0, 0, SCREEN_W, SCREEN_H);
}

UiAction uiTap(int16_t x, int16_t y) {
  uint8_t id = H_NONE;
  for (int i = nHits - 1; i >= 0; i--) {
    const Hit &h = hits[i];
    if (x >= h.x && x < h.x + h.w && y >= h.y && y < h.y + h.h) { id = h.id; break; }
  }
  if (id == H_NONE) return ACT_NONE;
  if (id == H_AIRCRAFT) { U.screen = (U.screen == SC_SELECT) ? SC_CABINA : SC_SELECT; return ACT_NONE; }
  if (id == H_PIN) { S.pinned = !S.pinned; return ACT_SAVE_SETTINGS; }
  if (id >= H_KEY0 && id < H_KEY0 + PG_COUNT) { U.page = (Page)(id - H_KEY0); U.xpage = XP_NONE; U.menuOpen = false; return ACT_NONE; }
  if (id == H_MENU) { U.menuOpen = !U.menuOpen; return ACT_NONE; }
  if (id == H_MENU_CLOSE) { U.menuOpen = false; return ACT_NONE; }
  if (id >= H_TILE0 && id < H_TILE0 + 16) { U.xpage = (XPage)tileMap[id - H_TILE0]; U.menuOpen = false; return ACT_NONE; }
  if (id >= H_MAINT0 && id < H_MAINT0 + 4) {
    const uint8_t k = kindIdx(), i = id - H_MAINT0;
    ST.maintF[k][i] = ST.acFlights[k]; ST.maintS[k][i] = ST.acSec[k]; U.storeDirty = true;
    return ACT_NONE;
  }
  if (id == H_HANG0 || id == H_HANG0 + 1) { S.acOverride = id == H_HANG0 ? 1 : 2; return ACT_SAVE_SETTINGS; }
  switch (id) {
    case H_SEL_VTOL: S.acOverride = 1; return ACT_SAVE_SETTINGS;
    case H_SEL_QUAD: S.acOverride = 2; return ACT_SAVE_SETTINGS;
    case H_SEL_AUTO: S.acOverride = 0; return ACT_SAVE_SETTINGS;
    case H_SEL_ENTER: U.screen = SC_CABINA; return ACT_NONE;
    case H_MAN0: U.manual[0] = !U.manual[0]; return ACT_NONE;
    case H_MAN1: U.manual[1] = !U.manual[1]; return ACT_NONE;
    case H_AJ_AIRCRAFT: U.screen = SC_SELECT; return ACT_NONE;
    case H_AJ_PIN: S.pinned = !S.pinned; return ACT_SAVE_SETTINGS;
    case H_AJ_CELLS: S.cells = S.cells == 0 ? 6 : (S.cells == 6 ? 4 : (S.cells == 4 ? 3 : 0)); return ACT_SAVE_SETTINGS;
    case H_AJ_WIFI: return ACT_START_PORTAL;
    case H_MAP_ZIN: if (S.mapZoom < mapZoomMaxUi()) S.mapZoom++; return ACT_SAVE_SETTINGS;
    case H_MAP_ZOUT: if (S.mapZoom > mapZoomMinUi()) S.mapZoom--; return ACT_SAVE_SETTINGS;
    case H_MAP_LAYER: S.mapLayer = S.mapLayer ? 0 : 1; return ACT_SAVE_SETTINGS;
    case H_METEO_HOP: return ACT_HOP_NOW;
    case H_RACE_LAP: raceLap(); return ACT_NONE;
    case H_RACE_RESET: raceReset(); if (!U.armedSince) RC.running = false; return ACT_NONE;
    case H_AJ_PACK: {
      static const uint16_t packs[] = {650, 850, 1300, 1500, 1800, 2200, 3000, 4000, 5000, 6000};
      uint8_t i = 0; while (i < 10 && packs[i] != S.packMah) i++;
      S.packMah = packs[(i + 1) % 10];
      return ACT_SAVE_SETTINGS;
    }
    default: return ACT_NONE;
  }
}
