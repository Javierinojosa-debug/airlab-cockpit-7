// Pantallas del menú MÁS (botón de la barra superior). Se incluye desde ui.cpp para usar sus
// colores y funciones de dibujo. Las teclas de abajo no cambian.

static const uint16_t C_ORANGE = rgb(0xff, 0x8a, 0x3d);
static const uint16_t C_TEAL = rgb(0x2e, 0xc4, 0xb6);
static const uint16_t C_PURPLE = rgb(0xb3, 0x8c, 0xff);

// ------------------------------------------------------------------ utilidades
static bool timeValid() { return time(nullptr) > 1700000000; }
static uint32_t nowEpoch() { return timeValid() ? (uint32_t)time(nullptr) : 0; }
static const char *fmtDay(uint32_t e) {
  static char b[8];
  if (!e) return "--";
  time_t t = e; struct tm tm; localtime_r(&t, &tm);
  snprintf(b, sizeof(b), "%02d/%02d", tm.tm_mday, tm.tm_mon + 1);
  return b;
}
static const char *fmtDayTime(uint32_t e) {
  static char b[20];
  if (!e) return "";
  time_t t = e; struct tm tm; localtime_r(&t, &tm);
  snprintf(b, sizeof(b), "%02d/%02d · %02d:%02d", tm.tm_mday, tm.tm_mon + 1, tm.tm_hour, tm.tm_min);
  return b;
}
static const char *ago(uint32_t e) {
  static char b[20];
  if (!e || !timeValid()) return e ? fmtDay(e) : "--";
  uint32_t d = nowEpoch() - e;
  if (d < 3600) snprintf(b, sizeof(b), "hace %lu min", (unsigned long)(d / 60));
  else if (d < 86400) snprintf(b, sizeof(b), "hace %lu h", (unsigned long)(d / 3600));
  else if (d < 2 * 86400) snprintf(b, sizeof(b), "ayer");
  else snprintf(b, sizeof(b), "%s", fmtDay(e));
  return b;
}
static const char *distTxt(float m, const char **unit) {
  static char b[16];
  if (m >= 1000) { snprintf(b, sizeof(b), "%s", num(m / 1000, 1)); *unit = "km"; }
  else { snprintf(b, sizeof(b), "%d", (int)roundf(m)); *unit = "m"; }
  return b;
}
static const char *hhmm(uint32_t sec) {
  static char b[12];
  snprintf(b, sizeof(b), "%lu:%02lu", (unsigned long)(sec / 3600), (unsigned long)((sec / 60) % 60));
  return b;
}
static const char *mss(uint32_t sec) {
  static char b[12];
  snprintf(b, sizeof(b), "%lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
  return b;
}
// Calidad del enlace en % (CRSF: LQ; MAVLink: RSSI); -1 sin dato
static int linkQ() {
  if (!fresh(T.tRadio, 5000)) return -1;
  return T.protocol == PR_CRSF ? T.lqUp : T.rssi * 100 / 254;
}
static uint16_t qColor(int q) { return q < 0 ? C_GREY : (q > 80 ? C_GREEN : (q >= 50 ? C_YELLOW : C_RED)); }
static uint16_t pctColor(int p) { return p < 0 ? C_GREY : (p >= 50 ? C_GREEN : (p >= 25 ? C_YELLOW : C_RED)); }

// Valor grande con su unidad detrás
static void valUnit(int16_t x, int16_t y, const char *v, const char *u, const GFXfont *f, uint16_t c,
                    const GFXfont *uf = &B612B16, uint16_t uc = C_ORANGE) {
  text(x, y, v, f, c);
  if (u && *u) text(x + textW(v, f) + 6, y, u, uf, uc);
}
// Etiqueta gris + valor debajo
static void stat(int16_t x, int16_t y, const char *label, const char *v, const char *u, uint16_t c = C_WHITE,
                 const GFXfont *f = &B612B20, const GFXfont *uf = &B612B13) {
  text(x, y, label, &B612R11, C_GREY);
  valUnit(x, y + 26, v, u, f, c, uf);
}
static void advice(int16_t x, int16_t y, int16_t w, int16_t h, const char *msg, uint16_t c, uint16_t bg) {
  box(x, y, w, h, bg, bg, 5);
  text(x + w / 2, y + h / 2 + 6, msg, &B612B13, c, AL_CENTER);
}

// ------------------------------------------------------------------ registro del vuelo en curso
struct FStats {
  bool active = false;
  uint32_t t0 = 0, tLast = 0;
  float vmax = 0, altMax = 0, distMax = 0, path = 0;
  int32_t pLat = 0, pLon = 0;
  uint8_t lqMin = 255;
  float vRestCell = 0, vEndCell = 0, vMinCell = 9;
  float irSum = 0; uint16_t irN = 0;
  int32_t mah0 = -1; float mahInt = 0;
  float iSum = 0; uint32_t iN = 0;
};
static FStats FS;
static float restCell = 0;   // V/celda en reposo justo antes de armar

static uint16_t flightMah() {
  if (T.mahUsed >= 0 && FS.mah0 >= 0 && T.mahUsed >= FS.mah0) return T.mahUsed - FS.mah0;
  return (uint16_t)FS.mahInt;
}
// Carga: en vuelo, la de reposo al armar menos los mAh gastados (la tensión cae con los acelerones)
static int battPctSmart() {
  if (FS.active && FS.vRestCell > 3.0f && S.packMah) {
    int p = pctFromCell(FS.vRestCell) - (int)(flightMah() * 100UL / S.packMah);
    return constrain(p, 0, 100);
  }
  return battPct();
}
static const FlightRec *logAt(uint8_t i) {   // 0 = el más reciente
  if (i >= ST.nLog) return nullptr;
  return &ST.log[(ST.headLog + LOG_N - 1 - i) % LOG_N];
}
static uint8_t kindIdx() { return isQuad() ? 1 : 0; }
// i-ésimo vuelo más reciente de la aeronave activa
static const FlightRec *logKind(uint8_t i) {
  for (uint8_t j = 0; j < ST.nLog; j++) {
    const FlightRec *r = logAt(j);
    if (r->kind == kindIdx() && i-- == 0) return r;
  }
  return nullptr;
}

// Gráficas: 2 min a 2 muestras/s
static const uint16_t GR_N = 240;
static float grAlt[GR_N], grSpd[GR_N], grVolt[GR_N];
static uint16_t grHead = 0, grCount = 0;

// Rescate: última posición buena en RAM
struct Good { bool valid = false; int32_t lat = 0, lon = 0; float alt = 0; uint32_t t = 0; uint8_t sats = 0; };
static Good RG;
static uint32_t lostAt = 0;

// Cronómetro de carreras
struct Race { uint32_t laps[40]; uint8_t n = 0; uint32_t lapStart = 0; bool away = false; bool running = false; };
static Race RC;
static void raceReset() { RC.n = 0; RC.lapStart = millis(); RC.away = false; RC.running = true; }
static void raceLap() {
  uint32_t now = millis();
  if (!RC.running) { raceReset(); return; }
  if (now - RC.lapStart < 3000) return;   // rebotes
  if (RC.n < 40) RC.laps[RC.n++] = now - RC.lapStart;
  else { memmove(RC.laps, RC.laps + 1, sizeof(uint32_t) * 39); RC.laps[39] = now - RC.lapStart; }
  RC.lapStart = now;
}

// Cobertura: rumbo (16) y anillos de distancia desde casa
static const float COV_EDGE[9] = {0, 50, 100, 200, 300, 500, 800, 1200, 1e9};
static int covRing(float d) { for (int i = 0; i < 8; i++) if (d < COV_EDGE[i + 1]) return i; return 7; }

static void statsUpdate() {
  const uint32_t now = millis();
  // última posición buena
  if (linkAlive() && T.fixType >= 3 && fresh(T.tPos) && !(T.lat == 0 && T.lon == 0)) {
    RG.valid = true; RG.lat = T.lat; RG.lon = T.lon; RG.alt = T.altRel; RG.t = now; RG.sats = T.sats;
  }
  static bool wasAlive = false;
  const bool alive = linkAlive();
  if (wasAlive && !alive) {
    lostAt = now;
    if (RG.valid) {
      ST.rLat = RG.lat; ST.rLon = RG.lon; ST.rAlt = (int16_t)RG.alt; ST.rEpoch = nowEpoch(); ST.rValid = 1;
      U.storeDirty = true;
    }
    // Enlace perdido en vuelo: abrir el rescate
    if (U.armedSince && U.screen == SC_CABINA) { U.xpage = XP_RESCUE; U.menuOpen = false; }
  }
  wasAlive = alive;

  // tensión en reposo antes de armar
  if (!U.armedSince && fresh(T.tSys, 3000) && T.voltage > 2.5f && T.current < 1.5f) restCell = cellV();

  if (U.armedSince && !FS.active) {
    FS = FStats(); FS.active = true; FS.t0 = FS.tLast = now; FS.vRestCell = restCell; FS.mah0 = T.mahUsed;
    raceReset();
  }
  if (FS.active && U.armedSince) {
    const float dt = (now - FS.tLast) / 1000.0f;
    FS.tLast = now;
    if (fresh(T.tHud) || fresh(T.tGps)) FS.vmax = max(FS.vmax, max(T.groundspeed, isQuad() ? 0.0f : T.airspeed) * 3.6f);
    if (fresh(T.tPos) || fresh(T.tHud)) FS.altMax = max(FS.altMax, T.altRel);
    if (T.hasHome && fresh(T.tPos)) FS.distMax = max(FS.distMax, T.homeDist);
    if (T.fixType >= 3 && fresh(T.tPos) && T.lat) {
      if (FS.pLat) {
        float dy = (T.lat - FS.pLat) * 0.0111f, dx = (T.lon - FS.pLon) * 0.0111f * cosf(T.lat * 1e-7f * DEG_TO_RAD);
        float d = sqrtf(dx * dx + dy * dy);
        if (d >= 3 && d < 300) { FS.path += d; FS.pLat = T.lat; FS.pLon = T.lon; }
        else if (d >= 300) { FS.pLat = T.lat; FS.pLon = T.lon; }
      } else { FS.pLat = T.lat; FS.pLon = T.lon; }
    }
    int q = linkQ();
    if (q >= 0) FS.lqMin = min((int)FS.lqMin, q);
    if (fresh(T.tSys, 3000) && T.voltage > 2.5f) {
      const float c = cellV();
      FS.vEndCell = c;
      if (T.current > 1) { FS.iSum += T.current; FS.iN++; FS.vMinCell = min(FS.vMinCell, c); }
      if (dt > 0 && dt < 2) FS.mahInt += T.current * dt / 3.6f;
      // Resistencia interna: caída de tensión por amperio en el primer minuto y medio
      if (now - FS.t0 < 90000 && T.current > 8 && FS.vRestCell > 3.0f) {
        float ir = (FS.vRestCell - c) / T.current * 1000.0f;
        if (ir > 0.5f && ir < 80) { FS.irSum += ir; FS.irN++; }
      }
    }
  }
  if (FS.active && !U.armedSince) {
    FS.active = false;
    const uint32_t sec = U.lastFlightSec;
    if (RG.valid) { ST.rLat = RG.lat; ST.rLon = RG.lon; ST.rAlt = (int16_t)RG.alt; ST.rEpoch = nowEpoch(); ST.rValid = 1; }
    if (sec >= 5) {
      FlightRec r{};
      r.epoch = nowEpoch(); r.sec = (uint16_t)min(sec, (uint32_t)65535);
      r.distMax = (uint16_t)min(FS.distMax, 65535.0f); r.path10 = (uint16_t)min(FS.path / 10, 65535.0f);
      r.mah = flightMah(); r.vmax10 = (uint16_t)min(FS.vmax * 10, 65535.0f); r.altMax = (uint16_t)max(0.0f, FS.altMax);
      r.vEnd100 = (uint16_t)(FS.vEndCell * 100); r.lqMin = FS.lqMin; r.kind = kindIdx();
      r.ir = FS.irN ? (uint8_t)min(255.0f, FS.irSum / FS.irN) : 0;
      ST.log[ST.headLog] = r;
      ST.headLog = (ST.headLog + 1) % LOG_N;
      if (ST.nLog < LOG_N) ST.nLog++;
      ST.acFlights[r.kind]++; ST.acSec[r.kind] += sec; ST.acLast[r.kind] = r.epoch;
    }
    U.storeDirty = true;
    RC.running = false;
  }

  // muestras a 2 Hz: gráficas y cobertura
  static uint32_t tSample = 0;
  if (now - tSample >= 500) {
    tSample = now;
    if (linkAlive()) {
      grAlt[grHead] = T.altRel;
      grSpd[grHead] = (isQuad() ? T.groundspeed : max(T.airspeed, T.groundspeed)) * 3.6f;
      grVolt[grHead] = fresh(T.tSys, 5000) ? T.voltage : 0;
      grHead = (grHead + 1) % GR_N;
      if (grCount < GR_N) grCount++;
    }
    int q = linkQ();
    if (U.armedSince && T.hasHome && fresh(T.tPos) && q >= 0 && T.homeDist > 5) {
      float bh = fmodf(T.homeBearing + 180, 360);
      int s = ((int)((bh + 11.25f) / 22.5f)) & 15, r = covRing(T.homeDist);
      uint8_t &n = ST.covN[s][r];
      ST.cov[s][r] = (uint8_t)((ST.cov[s][r] * (uint16_t)n + q) / (n + 1));
      if (n < 60) n++;   // media que se adapta a los cambios de antena
    }
  }

  // cronómetro automático: puerta = punto de despegue
  if (RC.running && isQuad() && T.hasHome && fresh(T.tPos)) {
    if (T.homeDist > 40) RC.away = true;
    else if (RC.away && T.homeDist < 15) { RC.away = false; raceLap(); }
  }
}

// ------------------------------------------------------------------ menú MÁS
struct Tile { XPage xp; const char *name; const char *desc; uint16_t color; };
static uint8_t tileMap[16];

static void tileIcon(XPage xp, int16_t x, int16_t y, uint16_t c) {
  // icono de 30x30 con esquina en x,y
  const int16_t cx = x + 15, cy = y + 15;
  switch (xp) {
    case XP_RADAR: gfx->drawCircle(cx, cy, 14, c); gfx->drawCircle(cx, cy, 8, c); gfx->fillCircle(cx + 6, cy - 7, 3, C_YELLOW); gfx->fillRect(cx - 2, cy - 2, 5, 5, c); break;
    case XP_RESCUE: gfx->drawCircle(cx, cy, 14, c); gfx->fillTriangle(cx, cy - 10, cx - 7, cy + 8, cx + 7, cy + 8, C_YELLOW); break;
    case XP_OBS: text(cx, cy + 9, "88", &B612B26, c, AL_CENTER); break;
    case XP_RACE: gfx->drawCircle(cx, cy + 2, 12, c); gfx->fillRect(cx - 3, y - 1, 7, 4, c); thickLine(cx, cy + 2, cx + 6, cy - 5, c, 2); break;
    case XP_VTOL: gfx->drawCircle(cx - 8, cy - 5, 6, c); gfx->drawCircle(cx + 8, cy - 5, 6, c); thickLine(x + 2, cy + 7, x + 28, cy + 7, c, 2); gfx->fillTriangle(x + 28, cy + 2, x + 28, cy + 12, x + 32, cy + 7, c); break;
    case XP_GRAPHS: thickLine(x, y + 24, x + 9, y + 12, c, 2); thickLine(x + 9, y + 12, x + 17, y + 18, c, 2); thickLine(x + 17, y + 18, x + 29, y + 4, c, 2); break;
    case XP_BATT: gfx->drawRect(x + 7, y + 3, 16, 26, c); gfx->fillRect(x + 11, y, 8, 3, c); gfx->fillRect(x + 9, y + 14, 12, 13, c); break;
    case XP_BHEALTH: gfx->drawRect(x + 2, y + 3, 16, 26, c); gfx->fillRect(x + 6, y, 8, 3, c); thickLine(x + 20, y + 20, x + 24, y + 14, C_GREEN, 2); thickLine(x + 24, y + 14, x + 30, y + 24, C_GREEN, 2); break;
    case XP_COVER: for (int i = 0; i < 6; i++) gfx->fillCircle(x + 4 + i * 5, y + 26 - (i % 3) * 8 - i * 2, 3, i < 3 ? C_GREEN : (i < 5 ? C_YELLOW : C_RED)); break;
    case XP_CHECK: gfx->drawRoundRect(x + 2, y + 2, 26, 26, 4, c); thickLine(x + 8, y + 15, x + 13, y + 21, c, 3); thickLine(x + 13, y + 21, x + 23, y + 8, c, 3); break;
    case XP_SUMMARY: for (int i = 0; i < 3; i++) { gfx->fillRect(x + 2, y + 5 + i * 9, 6, 5, c); gfx->fillRect(x + 11, y + 6 + i * 9, 18, 3, c); } break;
    case XP_LOG: gfx->drawRect(x + 4, y + 1, 22, 28, c); gfx->drawFastVLine(x + 9, y + 1, 28, c); for (int i = 0; i < 3; i++) gfx->drawFastHLine(x + 12, y + 8 + i * 6, 11, c); break;
    case XP_MAINT: gfx->drawCircle(x + 9, y + 9, 7, c); gfx->fillCircle(x + 9, y + 9, 3, C_BG); thickLine(x + 13, y + 13, x + 27, y + 27, c, 4); break;
    case XP_HANGAR: gfx->fillTriangle(cx, y + 2, x, y + 14, x + 30, y + 14, c); gfx->drawRect(x + 4, y + 14, 22, 15, c); gfx->fillRect(x + 11, y + 19, 8, 10, c); break;
    default: break;
  }
}

static void drawMenu(int16_t x, int16_t y, int16_t w, int16_t h) {
  box(x, y, w, h, C_BG, C_BORDER, 6);
  text(x + 14, y + 26, "MÁS PANTALLAS", &B612B16, C_CYAN);
  text(x + 170, y + 25, "Elige una. Las teclas de abajo siguen igual.", &B612R11, C_GREY);
  box(x + w - 54, y + 6, 46, 30, C_KEY, C_LINE, 5);
  thickLine(x + w - 39, y + 13, x + w - 23, y + 29, C_WHITE, 2);
  thickLine(x + w - 23, y + 13, x + w - 39, y + 29, C_WHITE, 2);
  addHit(x + w - 64, y, 64, 44, H_MENU_CLOSE);

  const bool q = isQuad();
  const Tile tiles[] = {
    {XP_RADAR, "Radar a casa", "Dónde está el dron", C_GREEN},
    {XP_RESCUE, "Rescate", "Última posición buena", C_RED},
    {XP_OBS, "Observador", "Cifras muy grandes", C_WHITE},
    q ? Tile{XP_RACE, "Cronómetro", "Vueltas y tiempos", C_MAGENTA} : Tile{XP_VTOL, "Transición", "Asistente VTOL", C_CYAN},
    {XP_GRAPHS, "Gráficas", "Altitud, vel., voltaje", C_CYAN},
    {XP_BATT, "Batería", "Tiempo que te queda", C_YELLOW},
    {XP_BHEALTH, "Salud batería", "Resistencia interna", C_YELLOW},
    {XP_COVER, "Cobertura", "Mapa del enlace", C_GREEN},
    {XP_CHECK, "Checklist", "Antes de despegar", C_GREEN},
    {XP_SUMMARY, "Resumen", "Último vuelo", C_TEAL},
    {XP_LOG, "Cuaderno", "Todos los vuelos", C_LIGHT},
    {XP_MAINT, "Mantenimiento", "Hélices, motores...", C_AMBER},
    {XP_HANGAR, "Hangar", "Tus aeronaves", C_LIGHT},
  };
  const int nT = sizeof(tiles) / sizeof(tiles[0]);
  const int cols = 5, gap = 8;
  const int16_t gx = x + 10, gy = y + 46, tw = (w - 20 - (cols - 1) * gap) / cols, th = (h - 56 - 2 * gap) / 3;
  for (int i = 0; i < nT; i++) {
    const Tile &t = tiles[i];
    int16_t tx = gx + (i % cols) * (tw + gap), ty = gy + (i / cols) * (th + gap);
    bool on = U.xpage == t.xp;
    box(tx, ty, tw, th, C_PANEL, on ? C_CYAN : C_BORDER, 8);
    gfx->fillRect(tx + 1, ty + 8, 3, th - 16, t.color);
    tileIcon(t.xp, tx + 14, ty + 12, t.color);
    text(tx + 14, ty + th - 30, t.name, &B612B13, C_WHITE);
    text(tx + 14, ty + th - 12, t.desc, &B612R11, C_GREY);
    tileMap[i] = t.xp;
    addHit(tx, ty, tw, th, H_TILE0 + i);
  }
  // hueco final: ayuda
  int16_t ix = gx + (nT % cols) * (tw + gap), iy = gy + (nT / cols) * (th + gap), iw = x + w - 10 - ix;
  box(ix, iy, iw, th, C_BG, C_BORDER, 8);
  text(ix + 14, iy + 26, "Para volver a las páginas de siempre,", &B612R11, C_LIGHT);
  text(ix + 14, iy + 44, "toca cualquier tecla de abajo.", &B612R11, C_LIGHT);
  text(ix + 14, iy + th - 14, "Si se pierde el enlace en vuelo, se abre RESCATE.", &B612R11, C_AMBER);
}

// ------------------------------------------------------------------ RADAR A CASA
static void drawRADAR(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[24];
  const int16_t R = (int16_t)min((float)(h / 2 - 16), w * 0.52f / 2);
  const float cx = x + R + 14, cy = y + h / 2 + 6;
  const bool pos = T.hasHome && fresh(T.tPos);
  float range = 150;
  { const float rs[] = {150, 300, 600, 1500, 3000, 6000, 15000}; for (float r2 : rs) { range = r2; if (!pos || T.homeDist < r2 * 0.85f) break; } }
  const uint16_t rc = rgb(0x1f, 0x7a, 0x5a);
  for (int i = 1; i <= 3; i++) gfx->drawCircle(cx, cy, R * i / 3, rc);
  gfx->drawFastHLine(cx - R, cy, 2 * R, rgb(0x14, 0x3a, 0x2e));
  gfx->drawFastVLine(cx, cy - R, 2 * R, rgb(0x14, 0x3a, 0x2e));
  text(cx, cy - R - 3, "N", &B612B13, C_WHITE, AL_CENTER);
  const char *u;
  const char *v = distTxt(range * 2 / 3, &u);
  snprintf(b, sizeof(b), "%s %s", v, u);
  text(cx + R * 0.47f + 4, cy - R * 0.47f, b, &B612R11, C_TEAL);
  v = distTxt(range, &u);
  snprintf(b, sizeof(b), "%s %s", v, u);
  text(cx + R * 0.71f + 4, cy - R * 0.71f, b, &B612R11, C_TEAL);
  // estela
  if (T.hasHome && trCount > 1) {
    const float kx = 0.0111f * cosf(T.homeLat * 1e-7f * DEG_TO_RAD);
    for (uint16_t i = 0; i < trCount; i += 2) {
      uint16_t k = (trHead + TRAIL_N - trCount + i) % TRAIL_N;
      float dx = (trLon[k] - T.homeLon) * kx, dy = (trLat[k] - T.homeLat) * 0.0111f;
      float px = cx + dx / range * R, py = cy - dy / range * R;
      if ((px - cx) * (px - cx) + (py - cy) * (py - cy) < R * R) gfx->fillCircle(px, py, 1, C_YELLOW);
    }
  }
  gfx->fillRect(cx - 5, cy - 5, 11, 11, C_TEAL);
  if (pos) {
    float bh = (T.homeBearing + 180) * DEG_TO_RAD;
    float r = min(T.homeDist / range, 1.0f) * R;
    float px = cx + sinf(bh) * r, py = cy - cosf(bh) * r;
    float a = T.heading * DEG_TO_RAD;
    float s = sinf(a), c = cosf(a);
    gfx->fillTriangle(px + s * 12, py - c * 12, px - c * 7 - s * 8, py - s * 7 + c * 8, px + c * 7 - s * 8, py + s * 7 + c * 8, C_WHITE);
  } else {
    text(cx, cy + R / 2, "SIN POSICIÓN", &B612B13, C_AMBER, AL_CENTER);
  }
  // columna de datos
  const int16_t rx = cx + R + 22;
  gfx->drawFastVLine(rx - 12, y + 4, h - 8, C_BORDER);
  const int16_t rowH = h / 4;
  int16_t yy = y + 14;
  v = pos ? distTxt(T.homeDist, &u) : "--";
  stat(rx, yy, "DISTANCIA", v, pos ? u : "", C_WHITE, &B612B26, &B612B16); yy += rowH;
  snprintf(b, sizeof(b), "%d", (int)roundf(T.altRel));
  stat(rx, yy, "ALTITUD", fresh(T.tPos, 5000) || fresh(T.tHud) ? b : "--", "m", C_WHITE, &B612B26, &B612B16); yy += rowH;
  snprintf(b, sizeof(b), "%d", (int)roundf(T.groundspeed * 3.6f));
  stat(rx, yy, "VELOCIDAD", fresh(T.tGps, 5000) || fresh(T.tHud) ? b : "--", "km/h", C_WHITE, &B612B26, &B612B16); yy += rowH;
  snprintf(b, sizeof(b), "%d°", (int)roundf(T.homeBearing));
  text(rx, yy, "RUMBO A CASA", &B612R11, C_GREY);
  if (pos) valUnit(rx, yy + 26, b, cardinal(T.homeBearing), &B612B26, C_WHITE, &B612B16, C_TEAL);
  else text(rx, yy + 26, "--", &B612B26, C_WHITE);
  // pantalla ancha: segunda columna con el vuelo en curso
  if (x + w - rx > 340) {
    const int16_t r2 = rx + 190;
    gfx->drawFastVLine(r2 - 12, y + 4, h - 8, C_BORDER);
    yy = y + 14;
    stat(r2, yy, "TIEMPO DE VUELO", U.armedSince ? mmss((millis() - U.armedSince) / 1000) : "--", "", C_WHITE, &B612B26); yy += rowH;
    v = FS.active ? distTxt(FS.distMax, &u) : "--";
    stat(r2, yy, "DISTANCIA MÁX.", v, FS.active ? u : "", C_WHITE, &B612B26, &B612B16); yy += rowH;
    snprintf(b, sizeof(b), "%d", (int)roundf(FS.altMax));
    stat(r2, yy, "ALTITUD MÁX.", FS.active ? b : "--", FS.active ? "m" : "", C_WHITE, &B612B26, &B612B16); yy += rowH;
    int p = battPctSmart();
    snprintf(b, sizeof(b), "%d", p);
    stat(r2, yy, "BATERÍA", p >= 0 ? b : "--", p >= 0 ? "%" : "", pctColor(p), &B612B26, &B612B16);
  }
}

// ------------------------------------------------------------------ RESCATE (pantalla completa)
static void drawRESCUE(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[48];
  const bool live = linkAlive() && RG.valid && fresh(T.tPos, 5000);
  const bool haveRam = RG.valid, haveMem = ST.rValid;
  const bool have = haveRam || haveMem;
  const int32_t lat = haveRam ? RG.lat : ST.rLat, lon = haveRam ? RG.lon : ST.rLon;
  const float alt = haveRam ? RG.alt : ST.rAlt;
  // aviso superior
  if (!linkAlive() && have) advice(x + 6, y + 6, w - 12, 34, "MODO RESCATE · ENLACE PERDIDO", C_WHITE, C_RED_BG);
  else if (live) advice(x + 6, y + 6, w - 12, 34, "RESCATE · ENLACE OK · POSICIÓN EN DIRECTO", C_GREEN, C_GREEN_BG);
  else if (have) advice(x + 6, y + 6, w - 12, 34, "RESCATE · ÚLTIMA POSICIÓN GUARDADA", C_AMBER, C_AMBER_BG);
  else advice(x + 6, y + 6, w - 12, 34, "RESCATE · AÚN NO HAY POSICIÓN GPS GUARDADA", C_LIGHT, C_PANEL);

  // distancia y rumbo desde el despegue
  float dist = -1, brg = 0;
  if (have && T.hasHome) {
    const double k = 1e-7 * DEG_TO_RAD;
    double dLat = (lat - T.homeLat) * k, dLon = (lon - T.homeLon) * k * cos(T.homeLat * k);
    dist = sqrt(dLat * dLat + dLon * dLon) * 6371000.0;
    brg = atan2(dLon, dLat) * RAD_TO_DEG; if (brg < 0) brg += 360;
  }
  // brújula con flecha (norte arriba)
  const float cx = x + 130, cy = y + 48 + 138, R = 110;
  gfx->drawCircle(cx, cy, R, C_LINE); gfx->drawCircle(cx, cy, R - 1, C_LINE);
  const char *nm[] = {"N", "E", "S", "O"};
  for (int i = 0; i < 4; i++) {
    float a = i * 90 * DEG_TO_RAD;
    text(cx + sinf(a) * (R - 16), cy - cosf(a) * (R - 16) + 6, nm[i], &B612B13, i == 0 ? C_RED : C_GREY, AL_CENTER);
  }
  if (dist >= 0) {
    float a = brg * DEG_TO_RAD, s = sinf(a), c = cosf(a);
    float tx = cx + s * 76, ty = cy - c * 76;
    gfx->fillTriangle(tx, ty, cx - c * 26 - s * 34, cy - s * 26 + c * 34, cx - s * 14, cy + c * 14, C_YELLOW);
    gfx->fillTriangle(tx, ty, cx + c * 26 - s * 34, cy + s * 26 + c * 34, cx - s * 14, cy + c * 14, C_YELLOW);
    // asta: rectángulo con dos triángulos
    float ax0 = cx - s * 10, ay0 = cy + c * 10, ax1 = cx - s * 70, ay1 = cy + c * 70;
    gfx->fillTriangle(ax0 - c * 5, ay0 - s * 5, ax0 + c * 5, ay0 + s * 5, ax1 + c * 5, ay1 + s * 5, C_YELLOW);
    gfx->fillTriangle(ax0 - c * 5, ay0 - s * 5, ax1 - c * 5, ay1 - s * 5, ax1 + c * 5, ay1 + s * 5, C_YELLOW);
    text(cx, y + h - 10, "Rumbo desde el punto de despegue", &B612R11, C_GREY, AL_CENTER);
  } else {
    text(cx, cy + 14, "?", &B612B40, C_GREY, AL_CENTER);
    text(cx, y + h - 10, have ? "Sin casa: usa las coordenadas" : "Esperando GPS 3D", &B612R11, C_GREY, AL_CENTER);
  }
  // datos
  const int16_t mx = x + 268;
  text(mx, y + 66, live ? "POSICIÓN ACTUAL" : "ÚLTIMA POSICIÓN BUENA", &B612R11, C_GREY);
  if (have) snprintf(b, sizeof(b), "%.5f, %.5f", lat * 1e-7, lon * 1e-7); else snprintf(b, sizeof(b), "--");
  text(mx, y + 92, b, &B612B20, C_WHITE);
  text(mx, y + 112, haveRam ? "Guardada en la memoria de la pantalla" : (haveMem ? "Recuperada de la memoria (vuelo anterior)" : ""), &B612R11, C_TEAL);
  const char *u = "";
  const char *dv = dist >= 0 ? distTxt(dist, &u) : "--";
  stat(mx, y + 146, "DISTANCIA", dv, dist >= 0 ? u : "", C_WHITE, &B612B26, &B612B16);
  snprintf(b, sizeof(b), "%d°", (int)roundf(brg));
  text(mx + 130, y + 146, "RUMBO", &B612R11, C_GREY);
  if (dist >= 0) valUnit(mx + 130, y + 172, b, cardinal(brg), &B612B26, C_WHITE, &B612B16, C_TEAL);
  else text(mx + 130, y + 172, "--", &B612B26, C_WHITE);
  uint32_t agoS = 0; bool agoOk = false;
  if (haveRam) { agoS = (millis() - RG.t) / 1000; agoOk = true; }
  else if (haveMem && ST.rEpoch && timeValid()) { agoS = nowEpoch() - ST.rEpoch; agoOk = true; }
  if (agoOk && agoS < 3600) snprintf(b, sizeof(b), "%s", mss(agoS));
  else if (agoOk) snprintf(b, sizeof(b), "%s", hhmm(agoS));
  else snprintf(b, sizeof(b), "--");
  stat(mx, y + 226, "HACE", b, agoOk && agoS >= 3600 ? "h" : "", C_WHITE, &B612B26, &B612B16);
  snprintf(b, sizeof(b), "%d", (int)roundf(alt));
  stat(mx + 130, y + 226, "ALT. FINAL", have ? b : "--", have ? "m" : "", C_WHITE, &B612B26, &B612B16);
  if (haveRam) { snprintf(b, sizeof(b), "GPS: %u satélites", RG.sats); text(mx, y + h - 10, b, &B612R11, C_GREY); }
  // minimapa
  const int16_t px = x + 520, py = y + 48, pw = x + w - 6 - px, ph = h - 54;
  if (have && mapTileCount()) {
    const double la = lat * 1e-7, lo = lon * 1e-7;
    const uint8_t z = min((uint8_t)16, mapZoomMaxUi());
    uint16_t miss = mapDraw(gfx->getFramebuffer(), SCREEN_W, px, py, pw, ph, la, lo, z, S.mapLayer);
    gfx->drawRect(px, py, pw, ph, C_BORDER);
    const float mcx = px + pw / 2, mcy = py + ph / 2;
    if (T.hasHome) {
      double hx, hy, ox, oy;
      mapProject(T.homeLat * 1e-7, T.homeLon * 1e-7, z, hx, hy);
      mapProject(la, lo, z, ox, oy);
      float hpx = mcx + (hx - ox), hpy = mcy + (hy - oy);
      if (hpx > px + 8 && hpx < px + pw - 8 && hpy > py + 8 && hpy < py + ph - 8) {
        gfx->fillCircle(hpx, hpy, 8, C_TEAL);
        text(hpx, hpy + 5, "H", &B612B13, C_BG, AL_CENTER);
      }
    }
    gfx->drawCircle(mcx, mcy, 12, C_RED); gfx->drawCircle(mcx, mcy, 11, C_RED);
    gfx->fillCircle(mcx, mcy, 4, C_RED);
    if (miss > 6) mapLabel(px + 8, py + ph - 8, "Fuera del mapa grabado", &B612R11, C_AMBER);
  } else {
    box(px, py, pw, ph, C_PANEL, C_BORDER, 6);
    text(px + pw / 2, py + ph / 2, have ? "Sin mapa grabado" : "Sin posición", &B612R11, C_GREY, AL_CENTER);
  }
}

// ------------------------------------------------------------------ OBSERVADOR (pantalla completa)
static void drawOBS(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[24], st[64];
  const char *dm = fresh(T.tHeartbeat) ? T.mode : "---";
  if (U.armedSince) snprintf(st, sizeof(st), "%s · ARMADO · %s", dm, mmss((millis() - U.armedSince) / 1000));
  else snprintf(st, sizeof(st), "%s · DESARMADO", dm);
  text(x + 12, y + 22, "OBSERVADOR", &B612B13, C_CYAN);
  text(x + w - 12, y + 22, st, &B612B13, U.armedSince ? C_RED : C_GREEN, AL_RIGHT);
  const int16_t top = y + 32, cw = w / 2, chh = (h - 32) / 2;
  gfx->drawFastVLine(x + cw, top + 6, h - 44, C_BORDER);
  gfx->drawFastHLine(x + 8, top + chh, w - 16, C_BORDER);
  struct Q { const char *lab; const char *v; const char *u; uint16_t c; } qd[4];
  static char v0[12], v1[12], v2[12], v3[12];
  snprintf(v0, sizeof(v0), "%d", (int)roundf(T.altRel));
  qd[0] = {"ALTITUD", fresh(T.tPos, 5000) || fresh(T.tHud) ? v0 : "--", "m", C_WHITE};
  const char *u = "m";
  if (T.hasHome && fresh(T.tPos, 5000)) snprintf(v1, sizeof(v1), "%s", distTxt(T.homeDist, &u)); else strcpy(v1, "--");
  qd[1] = {"DISTANCIA", v1, u, C_WHITE};
  int p = battPctSmart();
  if (p >= 0) snprintf(v2, sizeof(v2), "%d", p); else strcpy(v2, "--");
  qd[2] = {"BATERÍA", v2, "%", pctColor(p)};
  int q = linkQ();
  if (q >= 0) snprintf(v3, sizeof(v3), "%d", q); else strcpy(v3, "--");
  qd[3] = {T.protocol == PR_CRSF ? "ENLACE · LQ" : "ENLACE · RSSI", v3, "%", qColor(q)};
  for (int i = 0; i < 4; i++) {
    int16_t qx = x + (i % 2) * cw + 18, qy = top + (i / 2) * chh;
    text(qx, qy + 28, qd[i].lab, &B612B13, C_GREY);
    valUnit(qx, qy + chh - 22, qd[i].v, qd[i].u, &B612B64, qd[i].c, &B612B26, i >= 2 ? qd[i].c : C_ORANGE);
  }
  snprintf(b, sizeof(b), "%s", fresh(T.tSys, 5000) ? num(T.voltage, 1, " V") : "");
  text(x + w - 18, top + chh + 28, b, &B612B13, C_LIGHT, AL_RIGHT);
}

// ------------------------------------------------------------------ CRONÓMETRO DE CARRERAS (pantalla completa)
static const char *lapTxt(uint32_t ms) {
  static char b[4][16]; static uint8_t k = 0; char *o = b[k++ & 3];
  snprintf(o, 16, "%lu:%02lu,%lu", (unsigned long)(ms / 60000), (unsigned long)((ms / 1000) % 60), (unsigned long)((ms / 100) % 10));
  return o;
}
static void drawRACE(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[48];
  uint32_t best = 0, sum = 0;
  for (uint8_t i = 0; i < RC.n; i++) { sum += RC.laps[i]; if (!best || RC.laps[i] < best) best = RC.laps[i]; }
  const uint32_t cur = RC.running ? millis() - RC.lapStart : 0;
  const int16_t lw = w * 0.62f;
  text(x + 14, y + 20, "VUELTA", &B612B13, C_GREY);
  snprintf(b, sizeof(b), "%u", RC.n + (RC.running ? 1 : 0));
  text(x + 14, y + 92, b, &B612B64, C_WHITE);
  text(x + 190, y + 20, "TIEMPO ACTUAL", &B612B13, C_GREY);
  text(x + 190, y + 92, RC.running ? lapTxt(cur) : "--", &B612B64, C_WHITE);
  // diferencia con la mejor
  if (RC.running && best) {
    float d = ((int32_t)cur - (int32_t)best) / 1000.0f;
    snprintf(b, sizeof(b), "%s%s s vs. mejor vuelta", d >= 0 ? "+" : "", num(d, 1));
    advice(x + 14, y + 110, lw - 28, 36, b, d <= 0 ? C_GREEN : C_RED, d <= 0 ? C_GREEN_BG : C_RED_BG);
  } else {
    advice(x + 14, y + 110, lw - 28, 36, RC.running ? "Primera vuelta en curso" : "Arma para empezar o toca VUELTA", C_LIGHT, C_PANEL);
  }
  const int16_t sy = y + 170;
  stat(x + 14, sy, "MEJOR", best ? lapTxt(best) : "--", "", C_PURPLE, &B612B26);
  stat(x + 14 + (lw - 28) / 3, sy, "MEDIA", RC.n ? lapTxt(sum / RC.n) : "--", "", C_WHITE, &B612B26);
  stat(x + 14 + 2 * (lw - 28) / 3, sy, "ÚLTIMA", RC.n ? lapTxt(RC.laps[RC.n - 1]) : "--", "", C_WHITE, &B612B26);
  // últimas vueltas
  int16_t ly = sy + 62;
  int shown = 0;
  for (int i = RC.n - 1; i >= 0 && shown < 8; i--, shown++) {
    snprintf(b, sizeof(b), "V%d %s", i + 1, num(RC.laps[i] / 1000.0f, 1));
    text(x + 14 + (shown % 4) * ((lw - 28) / 4), ly + (shown / 4) * 20, b, &B612R11, RC.laps[i] == best ? C_PURPLE : C_GREY);
  }
  const bool gps = T.hasHome && fresh(T.tPos, 5000);
  text(x + 14, y + h - 8, gps ? "Puerta de salida: punto de despegue (GPS, radio 15 m)" : "Sin GPS: marca cada vuelta con el botón", &B612R11, C_GREY);
  // botones
  const int16_t bx = x + lw + 6, bw = x + w - 10 - bx;
  gfx->drawFastVLine(bx - 8, y + 8, h - 16, C_BORDER);
  box(bx, y + 10, bw, 170, C_GREEN_BG, C_GREEN, 10);
  text(bx + bw / 2, y + 108, "VUELTA", &B612B26, C_GREEN, AL_CENTER);
  addHit(bx, y + 10, bw, 170, H_RACE_LAP);
  box(bx, y + 192, bw, 56, C_KEY, C_LINE, 8);
  text(bx + bw / 2, y + 226, "REINICIAR", &B612B16, C_LIGHT, AL_CENTER);
  addHit(bx, y + 188, bw, 64, H_RACE_RESET);
  snprintf(b, sizeof(b), "%u vueltas · %s", RC.n, RC.n ? lapTxt(sum) : "0:00,0");
  text(bx + bw / 2, y + 280, b, &B612R11, C_LIGHT, AL_CENTER);
}

// ------------------------------------------------------------------ ASISTENTE DE TRANSICIÓN VTOL
// Stallion (manual de Flightory): AIRSPEED_MIN = 12 m/s; transición completa Q_TRANSITION_MS = 7 s después
static const float VTOL_VMIN = 12.0f;
static void drawVTOL(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[64];
  const bool hb = fresh(T.tHeartbeat);
  const bool qmode = hb && T.mode[0] == 'Q';
  const float as = T.airspeed;
  int phase = -1;
  if (hb) {
    if (!strncmp(T.mode, "QHOVER", 6)) phase = 0;
    else if (qmode) phase = 1;
    else if (T.armed && as < VTOL_VMIN) phase = 2;
    else phase = 3;
  }
  const char *ph[] = {"QHOVER", "QLOITER", "TRANSICIÓN", "AVIÓN"};
  const int16_t pw = (w - 18) / 4;
  for (int i = 0; i < 4; i++) {
    bool on = i == phase;
    box(x + i * (pw + 6), y, pw, 34, on ? C_TEAL : C_KEY, on ? C_TEAL : C_BORDER, 5);
    text(x + i * (pw + 6) + pw / 2, y + 22, (i == 1 && qmode && phase == 1) ? T.mode : (i == 3 && phase == 3 ? T.mode : ph[i]),
         &B612B11, on ? C_BG : C_LIGHT, AL_CENTER);
  }
  // velocidad
  const int16_t vy = y + 52;
  text(x, vy + 12, "VELOCIDAD (TUBO PITOT)", &B612R11, C_GREY);
  const float vmax = 90;   // km/h de escala
  const int16_t bw = w, bh = 36;
  gfx->fillRoundRect(x, vy + 20, bw, bh, 4, C_KEY);
  float kmh = as * 3.6f;
  int16_t fw = (int16_t)(min(kmh / vmax, 1.0f) * bw);
  if (!fresh(T.tHud)) fw = 0;
  if (fw > 2) gfx->fillRoundRect(x, vy + 20, fw, bh, 4, kmh >= VTOL_VMIN * 3.6f ? C_GREEN : C_YELLOW);
  snprintf(b, sizeof(b), "%d km/h", (int)roundf(kmh));
  text(x + 10, vy + 45, fresh(T.tHud) ? b : "-- km/h", &B612B16, fw > 100 ? C_BG : C_WHITE);
  int16_t mx = x + (int16_t)(VTOL_VMIN * 3.6f / vmax * bw);
  gfx->fillRect(mx - 1, vy + 14, 3, bh + 12, C_WHITE);
  snprintf(b, sizeof(b), "mín. para avión %d km/h", (int)roundf(VTOL_VMIN * 3.6f));
  text(mx, vy + 76, b, &B612R11, C_LIGHT, AL_CENTER);
  // datos
  const int16_t dy = vy + 96, cw = w / 3;
  snprintf(b, sizeof(b), "%d", (int)roundf(T.altRel));
  stat(x, dy, "ALTURA", b, "m", T.altRel >= 30 ? C_GREEN : C_AMBER, &B612B26, &B612B16);
  stat(x + cw, dy, "BATERÍA", fresh(T.tSys, 5000) ? num(T.voltage, 1) : "--", "V", pctColor(battPctSmart()), &B612B26, &B612B16);
  int q = linkQ();
  snprintf(b, sizeof(b), "%d", q);
  stat(x + 2 * cw, dy, T.protocol == PR_CRSF ? "ENLACE LQ" : "ENLACE RSSI", q >= 0 ? b : "--", "%", qColor(q), &B612B26, &B612B16);
  // consejo
  const char *m; uint16_t c, bg;
  if (!hb) { m = "SIN TELEMETRÍA DEL STALLION"; c = C_LIGHT; bg = C_PANEL; }
  else if (!T.armed) { m = "ARMA EN QHOVER Y SUBE A UNA ALTURA SEGURA"; c = C_LIGHT; bg = C_PANEL; }
  else if (qmode && T.altRel < 30) { m = "SUBE A 30 m ANTES DE TRANSICIONAR"; c = C_AMBER; bg = C_AMBER_BG; }
  else if (qmode) { m = "LISTO · CAMBIA A FBWA PARA TRANSICIONAR"; c = C_GREEN; bg = C_GREEN_BG; }
  else if (phase == 2) { m = "GANA VELOCIDAD · TRANSICIÓN EN CURSO"; c = C_AMBER; bg = C_AMBER_BG; }
  else { m = "VUELO DE AVIÓN · TRANSICIÓN COMPLETADA"; c = C_GREEN; bg = C_GREEN_BG; }
  advice(x, y + h - 76, w, 38, m, c, bg);
  text(x, y + h - 22, "Stallion: AIRSPEED_MIN 12 m/s; la transición termina unos 7 s", &B612R11, C_GREY);
  text(x, y + h - 6, "después (Q_TRANSITION_MS). 30 m es la altura segura sugerida.", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ GRÁFICAS EN VIVO
static void graph(int16_t x, int16_t y, int16_t w, int16_t h, const float *buf, const char *label, const char *val, uint16_t c, bool skipZero) {
  text(x, y + 12, label, &B612B11, c);
  text(x + w, y + 14, val, &B612B16, C_WHITE, AL_RIGHT);
  const int16_t gy = y + 20, gh = h - 26;
  gfx->drawFastHLine(x, gy + gh, w, C_BORDER);
  if (grCount < 2) { text(x + w / 2, gy + gh / 2 + 4, "esperando datos", &B612R11, C_GREY, AL_CENTER); return; }
  float lo = 1e9, hi = -1e9;
  for (uint16_t i = 0; i < grCount; i++) {
    float v = buf[(grHead + GR_N - grCount + i) % GR_N];
    if (skipZero && v <= 0) continue;
    lo = min(lo, v); hi = max(hi, v);
  }
  if (lo > hi) return;
  if (hi - lo < 1) { hi += 0.5f; lo -= 0.5f; }
  float pad = (hi - lo) * 0.1f; lo -= pad; hi += pad;
  float px = -1, py = 0;
  for (uint16_t i = 0; i < grCount; i++) {
    float v = buf[(grHead + GR_N - grCount + i) % GR_N];
    if (skipZero && v <= 0) { px = -1; continue; }
    float xx = x + (float)i * (w - 1) / (GR_N - 1) + (w - 1) * (float)(GR_N - grCount) / (GR_N - 1);
    float yy = gy + gh - (v - lo) / (hi - lo) * gh;
    if (px >= 0) thickLine(px, py, xx, yy, c, 2);
    px = xx; py = yy;
  }
}
static void drawGRAPHS(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[3][16];
  const int16_t gh = (h - 16) / 3;
  snprintf(b[0], 16, "%d m", (int)roundf(T.altRel));
  snprintf(b[1], 16, "%d km/h", (int)roundf((isQuad() ? T.groundspeed : max(T.airspeed, T.groundspeed)) * 3.6f));
  snprintf(b[2], 16, "%s", num(T.voltage, 1, " V"));
  graph(x, y, w, gh - 6, grAlt, "ALTITUD", b[0], C_TEAL, false);
  graph(x, y + gh, w, gh - 6, grSpd, "VELOCIDAD", b[1], C_YELLOW, false);
  graph(x, y + 2 * gh, w, gh - 6, grVolt, "VOLTAJE", fresh(T.tSys, 5000) ? b[2] : "--", C_ORANGE, true);
  text(x + w / 2, y + h - 2, "Últimos 2 minutos · las caídas de voltaje son los acelerones", &B612R11, C_GREY, AL_CENTER);
}

// ------------------------------------------------------------------ BATERÍA INTELIGENTE
static void drawBATT(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[48];
  const int p = battPctSmart();
  // batería dibujada
  const int16_t bw = 112, bh = h - 74, bx = x + 4, by = y + 18;
  gfx->fillRoundRect(bx + bw / 2 - 22, by - 10, 44, 12, 3, C_LIGHT);
  gfx->drawRoundRect(bx, by, bw, bh, 10, C_WHITE); gfx->drawRoundRect(bx + 1, by + 1, bw - 2, bh - 2, 9, C_WHITE);
  const int16_t inH = bh - 12;
  int16_t fh = p >= 0 ? inH * p / 100 : 0;
  if (fh > 0) gfx->fillRoundRect(bx + 6, by + 6 + inH - fh, bw - 12, fh, 5, pctColor(p));
  snprintf(b, sizeof(b), "%d%%", p);
  text(bx + bw / 2, by + 44, p >= 0 ? b : "--", &B612B26, C_WHITE, AL_CENTER);
  snprintf(b, sizeof(b), "%s V/c", num(cellV(), 2));
  if (fresh(T.tSys, 5000)) text(bx + bw / 2, by + bh - 20, b, &B612B13, fh > 40 ? C_BG : C_WHITE, AL_CENTER);
  snprintf(b, sizeof(b), "%dS · %s mAh", cellCount(), num(S.packMah, 0));
  text(bx + bw / 2, y + h - 30, b, &B612R11, C_LIGHT, AL_CENTER);
  text(bx + bw / 2, y + h - 14, "capacidad en AJUST", &B612R11, C_GREY, AL_CENTER);

  // estimación
  const int16_t rx = x + bw + 24, rw = x + w - rx;
  float avgA = 0; bool est = false;
  if (FS.active && FS.iN > 10) avgA = FS.iSum / FS.iN;
  else if (const FlightRec *r = logKind(0)) { if (r->sec > 30 && r->mah) { avgA = r->mah * 3.6f / r->sec; est = true; } }
  float capLeft = S.packMah * max(0, p) / 100.0f;
  float usable = capLeft - 0.2f * S.packMah;   // reserva del 20 %
  float minLeft = (avgA > 0.5f && p >= 0) ? usable / (avgA * 1000.0f / 60.0f) : -1;
  if (minLeft < 0 && avgA > 0.5f && p >= 0) minLeft = 0;
  text(rx, y + 14, "TIEMPO DE VUELO RESTANTE", &B612R11, C_GREY);
  if (minLeft >= 0) snprintf(b, sizeof(b), "%s", mss((uint32_t)(minLeft * 60))); else snprintf(b, sizeof(b), "--");
  valUnit(rx, y + 62, b, "min", &B612B40, minLeft < 0 ? C_GREY : (minLeft < 1 ? C_RED : (minLeft < 3 ? C_AMBER : C_WHITE)), &B612B16);
  // vuelta a casa (a 8 m/s si no hay velocidad media)
  float retMin = T.hasHome ? T.homeDist / 8.0f / 60.0f : 0;
  float vuelve = minLeft - retMin;
  if (minLeft < 0) advice(rx, y + 76, rw, 34, est ? "SIN DATOS AÚN" : "ARMA PARA ESTIMAR", C_LIGHT, C_PANEL);
  else if (vuelve <= 0) advice(rx, y + 76, rw, 34, "VUELVE YA A CASA", C_WHITE, C_RED_BG);
  else { snprintf(b, sizeof(b), "VUELVE EN %s", mss((uint32_t)(vuelve * 60))); advice(rx, y + 76, rw, 34, b, C_YELLOW, C_AMBER_BG); }
  const int16_t sy = y + 130, sw = rw / 3;
  stat(rx, sy, "CONSUMO", fresh(T.tSys, 5000) ? num(T.current, 0) : "--", "A", C_WHITE);
  stat(rx + sw, sy, "MEDIA", avgA > 0 ? num(avgA, 0) : "--", "A", C_WHITE);
  snprintf(b, sizeof(b), "%u", FS.active ? flightMah() : 0);
  stat(rx + 2 * sw, sy, "USADO", FS.active ? b : "--", "mAh", C_WHITE);
  int16_t ny = sy + 60;
  if (T.hasHome && fresh(T.tPos, 5000)) {
    const char *u; const char *v = distTxt(T.homeDist, &u);
    snprintf(b, sizeof(b), "Casa a %s %s · margen de vuelta incluido", v, u);
    text(rx, ny, b, &B612R11, C_LIGHT);
  } else text(rx, ny, "Sin GPS: no se descuenta la vuelta a casa", &B612R11, C_LIGHT);
  text(rx, ny + 18, est ? "Estimado con el consumo medio del último vuelo" : "Deja un 20 % de reserva en la batería", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ SALUD DE LA BATERÍA
static void drawBHEALTH(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[48];
  const uint8_t cells = cellCount();
  snprintf(b, sizeof(b), "BATERÍA %dS · %s mAh", cells, num(S.packMah, 0));
  text(x, y + 14, b, &B612B16, C_WHITE);
  int withIr = 0;
  for (uint8_t i = 0; i < ST.nLog; i++) if (logAt(i)->ir) withIr++;
  snprintf(b, sizeof(b), "%d vuelos medidos", withIr);
  text(x + w, y + 14, b, &B612R11, C_GREY, AL_RIGHT);
  // tensiones
  const FlightRec *last = nullptr;
  for (uint8_t i = 0; i < ST.nLog && !last; i++) if (logAt(i)->ir) last = logAt(i);
  float rest = FS.active ? FS.vRestCell : restCell;
  float load = FS.active && FS.vMinCell < 9 ? FS.vMinCell : 0;
  const int16_t cw = w / 3, sy = y + 34;
  stat(x, sy, "EN REPOSO", rest > 3 ? num(rest * cells, 1) : "--", "V", C_WHITE, &B612B20);
  stat(x + cw, sy, "MÍN. CON CARGA", load > 3 ? num(load * cells, 1) : "--", "V", C_WHITE, &B612B20);
  stat(x + 2 * cw, sy, "CAÍDA", (rest > 3 && load > 3) ? num((rest - load) * cells, 1) : "--", "V", C_WHITE, &B612B20);
  // resistencia interna
  float ir = FS.active && FS.irN ? FS.irSum / FS.irN : (last ? last->ir : 0);
  const int16_t iy = sy + 62;
  text(x, iy, "RESISTENCIA INTERNA ESTIMADA", &B612R11, C_GREY);
  uint16_t ic = ir <= 0 ? C_GREY : (ir < 12 ? C_GREEN : (ir < 20 ? C_YELLOW : C_RED));
  valUnit(x, iy + 30, ir > 0 ? num(ir, 0) : "--", "mOhm/celda", &B612B26, ic, &B612B13);
  const int16_t gy = iy + 42, gw = w;
  gfx->fillRect(x, gy, gw * 12 / 30, 10, C_GREEN);
  gfx->fillRect(x + gw * 12 / 30, gy, gw * 8 / 30, 10, C_YELLOW);
  gfx->fillRect(x + gw * 20 / 30, gy, gw - gw * 20 / 30, 10, C_RED);
  if (ir > 0) { int16_t mx = x + (int16_t)(min(ir, 30.0f) / 30 * gw); gfx->fillTriangle(mx, gy - 2, mx - 6, gy - 11, mx + 6, gy - 11, C_WHITE); }
  text(x, gy + 24, "nueva", &B612R11, C_GREY);
  text(x + gw / 2, gy + 24, "usada", &B612R11, C_GREY, AL_CENTER);
  text(x + gw, gy + 24, "retirar", &B612R11, C_GREY, AL_RIGHT);
  const char *adv = ir <= 0 ? "Se mide al acelerar fuerte en el primer minuto de vuelo" :
                    ir < 12 ? "En buen estado" : ir < 20 ? "Empieza a cansarse: vuelos más cortos" : "Muy gastada: plantéate retirarla";
  text(x, gy + 44, adv, &B612R13, ic == C_GREY ? C_LIGHT : ic);
  // historial
  const int16_t hy = gy + 60, hh = y + h - 18 - hy;
  if (hh > 30) {
    int n = 0; float vals[12];
    for (uint8_t i = 0; i < ST.nLog && n < 12; i++) if (logAt(i)->ir) vals[n++] = logAt(i)->ir;
    const int16_t bwid = (w - 11 * 4) / 12;
    for (int i = 0; i < n; i++) {
      float v = vals[n - 1 - i];
      int16_t bh = (int16_t)(min(v, 30.0f) / 30 * hh);
      gfx->fillRect(x + i * (bwid + 4), hy + hh - bh, bwid, bh, v < 12 ? C_GREEN : (v < 20 ? C_YELLOW : C_RED));
    }
    if (!n) text(x + w / 2, hy + hh / 2, "Sin historial todavía", &B612R11, C_GREY, AL_CENTER);
  }
  text(x, y + h - 2, "Últimos vuelos, todos los packs juntos", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ MAPA DE COBERTURA DEL ENLACE
static void drawCOVER(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[48];
  const int16_t R = (int16_t)min((float)(h / 2 - 16), w * 0.52f / 2);
  const float cx = x + R + 14, cy = y + h / 2 + 4;
  const uint16_t rc = rgb(0x2a, 0x35, 0x42);
  // anillos a escala uniforme por tramos
  for (int r = 2; r <= 8; r += 2) gfx->drawCircle(cx, cy, R * r / 8, rc);
  text(cx, cy - R - 3, "N", &B612B13, C_WHITE, AL_CENTER);
  text(cx + R * 0.5f * 0.7f + 3, cy - R * 0.5f * 0.7f, "300 m", &B612R11, C_GREY);
  text(cx + R * 0.71f + 3, cy - R * 0.71f, "1,2 km", &B612R11, C_GREY);
  gfx->fillRect(cx - 4, cy - 4, 9, 9, C_TEAL);
  int worstS = -1, worstR = 0; int worstQ = 101; int cells = 0;
  for (int s = 0; s < 16; s++) for (int r = 0; r < 8; r++) {
    if (!ST.covN[s][r]) continue;
    cells++;
    float a = s * 22.5f * DEG_TO_RAD, rr = R * (r + 0.5f) / 8;
    int q = ST.cov[s][r];
    gfx->fillCircle(cx + sinf(a) * rr, cy - cosf(a) * rr, 5, qColor(q));
    if (ST.covN[s][r] >= 3 && q < worstQ) { worstQ = q; worstS = s; worstR = r; }
  }
  const int16_t rx = cx + R + 24;
  text(rx, y + 16, "ZONA DÉBIL", &B612R11, C_GREY);
  if (worstS >= 0 && worstQ < 80) {
    snprintf(b, sizeof(b), "%s · %d°", cardinal(worstS * 22.5f), (int)(worstS * 22.5f));
    text(rx, y + 44, b, &B612B20, qColor(worstQ));
    snprintf(b, sizeof(b), "a partir de %d m · LQ %d%%", (int)COV_EDGE[worstR], worstQ);
    text(rx, y + 64, b, &B612R11, C_LIGHT);
  } else {
    text(rx, y + 44, cells ? "NINGUNA" : "--", &B612B20, cells ? C_GREEN : C_GREY);
    text(rx, y + 64, cells ? "Enlace por encima del 80 %" : "Se rellena al volar", &B612R11, C_LIGHT);
  }
  const char *lg[] = {"LQ > 80 %", "LQ 50-80 %", "LQ < 50 %"};
  const uint16_t lc[] = {C_GREEN, C_YELLOW, C_RED};
  for (int i = 0; i < 3; i++) { gfx->fillCircle(rx + 6, y + 104 + i * 24, 5, lc[i]); text(rx + 20, y + 109 + i * 24, lg[i], &B612R11, C_LIGHT); }
  snprintf(b, sizeof(b), "%u vuelos acumulados", ST.acFlights[0] + ST.acFlights[1]);
  text(rx, y + 196, b, &B612R11, C_GREY);
  text(rx, y + 214, "Rumbo y distancia desde", &B612R11, C_GREY);
  text(rx, y + 230, "el punto de despegue.", &B612R11, C_GREY);
  text(rx, y + 254, "Úsalo en el mismo sitio:", &B612R11, C_GREY);
  text(rx, y + 270, "cada campo es distinto.", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ CHECKLIST PRE-VUELO
enum ChkSt : uint8_t { CK_OK, CK_WARN, CK_BAD, CK_NA };
static void chkIcon(int16_t x, int16_t y, ChkSt s) {
  uint16_t c = s == CK_OK ? C_GREEN : (s == CK_WARN ? C_YELLOW : (s == CK_BAD ? C_RED : C_GREY));
  gfx->fillCircle(x + 9, y, 9, c == C_GREY ? C_KEY : rgb(0x10, 0x20, 0x16));
  gfx->drawCircle(x + 9, y, 9, c);
  if (s == CK_OK) { thickLine(x + 4, y, x + 8, y + 4, c, 2); thickLine(x + 8, y + 4, x + 14, y - 4, c, 2); }
  else if (s == CK_WARN) { gfx->fillRect(x + 8, y - 5, 3, 7, c); gfx->fillRect(x + 8, y + 4, 3, 2, c); }
  else if (s == CK_BAD) { thickLine(x + 5, y - 4, x + 13, y + 4, c, 2); thickLine(x + 13, y - 4, x + 5, y + 4, c, 2); }
  else gfx->fillRect(x + 5, y - 1, 9, 2, c);
}
static void drawCHECK(int16_t x, int16_t y, int16_t w, int16_t h) {
  struct It { char t[44]; char d[30]; ChkSt s; int hit; } it[10];
  int n = 0;
  auto add = [&](ChkSt s, const char *t, const char *d = "", int hit = 0) {
    if (n >= 10) return;
    it[n].s = s; strncpy(it[n].t, t, 43); it[n].t[43] = 0; strncpy(it[n].d, d, 29); it[n].d[29] = 0; it[n].hit = hit; n++;
  };
  char t[48], d[32];
  const bool q = isQuad();
  int lq = linkQ();
  snprintf(t, sizeof(t), "Enlace · %s %d%%", T.protocol == PR_CRSF ? "LQ" : "RSSI", max(lq, 0));
  add(lq < 0 ? CK_BAD : (lq >= 90 ? CK_OK : (lq >= 70 ? CK_WARN : CK_BAD)), lq < 0 ? "Enlace · sin datos" : t, lq >= 0 && lq < 90 ? "acerca la emisora" : "");
  if (fresh(T.tSys, 5000) && T.voltage > 2.5f) {
    float c = cellV();
    snprintf(t, sizeof(t), "Batería %dS · %s V/c", cellCount(), num(c, 2));
    add(c >= 4.0f ? CK_OK : (c >= 3.85f ? CK_WARN : CK_BAD), t, c >= 4.0f ? "" : (c >= 3.85f ? "no está llena" : "cambia la batería"));
  } else add(CK_BAD, "Batería · sin datos");
  if (!T.tGps) add(CK_NA, "GPS · no envía datos", q ? "vuelo sin rescate GPS" : "");
  else {
    snprintf(t, sizeof(t), "GPS · %u satélites%s", T.sats, T.fixType >= 3 ? ", fix 3D" : "");
    snprintf(d, sizeof(d), "esperando 8 sat...");
    add(T.fixType >= 3 && T.sats >= 8 ? CK_OK : (T.fixType >= 3 ? CK_WARN : CK_BAD), t, T.fixType >= 3 && T.sats >= 8 ? "" : d);
  }
  if (fresh(T.tHeartbeat)) {
    snprintf(t, sizeof(t), "Modo de vuelo · %s", T.mode);
    bool bad = !strcmp(T.mode, "FAILSAFE") || !strcmp(T.mode, "!ERR") || !strcmp(T.mode, "WAIT");
    bool warn = !q && !(T.mode[0] == 'Q');
    add(bad ? CK_BAD : (warn ? CK_WARN : CK_OK), t, bad ? "revisa la FC" : (warn ? "despega en QHOVER" : ""));
    add(T.armed ? CK_WARN : CK_OK, T.armed ? "Motores ARMADOS" : "Gas abajo · desarmado", T.armed ? "¡cuidado!" : "");
  } else add(CK_BAD, "Modo de vuelo · sin datos");
  if (!q && T.protocol == PR_MAVLINK) {
    bool ekf = fresh(T.tEkf) && T.ekfVel < 0.5f && T.ekfPosH < 0.5f && T.ekfCompass < 0.5f;
    add(ekf ? CK_OK : CK_WARN, "EKF y brújula", ekf ? "" : "espera a que converja");
  }
  if (W.ok && millis() - W.tFetch < 30 * 60000UL) {
    float g = max(W.gust, W.gustMax3h);
    snprintf(t, sizeof(t), "Viento · rachas de %d km/h", (int)roundf(g));
    add(g < 30 ? CK_OK : (g < 40 ? CK_WARN : CK_BAD), t, g < 30 ? "" : "vuelo exigente");
  } else add(CK_NA, "Meteo · sin datos recientes", "ACTUALIZAR en METEO");
  float tkm;
  if (trafficFresh()) {
    int ti = nearestLowTraffic(tkm);
    if (ti >= 0 && tkm < 5) { snprintf(t, sizeof(t), "Tráfico a %s km", num(tkm, 1)); add(tkm < 2 ? CK_BAD : CK_WARN, t, TR.p[ti].name); }
    else add(CK_OK, "Sin tráfico aéreo bajo cerca");
  } else add(CK_NA, "Tráfico ADS-B · sin datos");
  add(U.manual[1] ? CK_OK : CK_WARN, q ? "Hélices bien apretadas" : "Hélices, tornillería y pitot", U.manual[1] ? "" : "toca para confirmar", H_MAN1);

  const int16_t rowH = min(30, (h - 50) / n);
  for (int i = 0; i < n; i++) {
    int16_t yy = y + 10 + i * rowH;
    chkIcon(x + 2, yy, it[i].s);
    text(x + 30, yy + 5, it[i].t, &B612R13, it[i].s == CK_NA ? C_GREY : C_WHITE);
    if (it[i].d[0]) text(x + w, yy + 5, it[i].d, &B612R11, it[i].s == CK_BAD ? C_RED : (it[i].s == CK_WARN ? C_YELLOW : C_GREY), AL_RIGHT);
    if (it[i].hit) addHit(x, yy - rowH / 2, w, rowH, it[i].hit);
  }
  int firstBad = -1, firstWarn = -1;
  for (int i = 0; i < n; i++) { if (it[i].s == CK_BAD && firstBad < 0) firstBad = i; if (it[i].s == CK_WARN && firstWarn < 0) firstWarn = i; }
  char v[64];
  if (firstBad >= 0) { snprintf(v, sizeof(v), "NO DESPEGUES · %s", it[firstBad].t); advice(x, y + h - 36, w, 36, v, C_WHITE, C_RED_BG); }
  else if (firstWarn >= 0) { snprintf(v, sizeof(v), "CASI LISTO · %s", it[firstWarn].d[0] ? it[firstWarn].d : it[firstWarn].t); advice(x, y + h - 36, w, 36, v, C_YELLOW, C_AMBER_BG); }
  else advice(x, y + h - 36, w, 36, "TODO LISTO · BUEN VUELO", C_GREEN, C_GREEN_BG);
}

// ------------------------------------------------------------------ RESUMEN DEL VUELO
static void drawSUMMARY(int16_t x, int16_t y, int16_t w, int16_t h) {
  FlightRec r{};
  bool liveF = FS.active;
  const FlightRec *last = logKind(0);
  if (liveF) {
    r.sec = (millis() - FS.t0) / 1000; r.distMax = FS.distMax; r.path10 = FS.path / 10; r.mah = flightMah();
    r.vmax10 = FS.vmax * 10; r.altMax = max(0.0f, FS.altMax); r.lqMin = FS.lqMin; r.vEnd100 = FS.vEndCell * 100;
  } else if (last) r = *last;
  else {
    text(x + w / 2, y + h / 2 - 10, "Aún no hay vuelos registrados", &B612B16, C_LIGHT, AL_CENTER);
    text(x + w / 2, y + h / 2 + 14, "El resumen aparece al desarmar", &B612R11, C_GREY, AL_CENTER);
    return;
  }
  text(x, y + 12, liveF ? "VUELO EN CURSO" : "ÚLTIMO VUELO", &B612B11, liveF ? C_RED : C_TEAL);
  if (!liveF && r.epoch) text(x + w, y + 12, fmtDayTime(r.epoch), &B612R11, C_GREY, AL_RIGHT);
  gfx->drawFastHLine(x, y + 20, w, C_TEAL);
  char v[9][16]; const char *u[9]; uint16_t c[9];
  for (int i = 0; i < 9; i++) c[i] = C_WHITE;
  snprintf(v[0], 16, "%s", mss(r.sec)); u[0] = "";
  snprintf(v[1], 16, "%d", (r.vmax10 + 5) / 10); u[1] = "km/h";
  snprintf(v[2], 16, "%u", r.altMax); u[2] = "m";
  snprintf(v[3], 16, "%s", distTxt(r.distMax, &u[3]));
  snprintf(v[4], 16, "%s", distTxt(r.path10 * 10.0f, &u[4]));
  snprintf(v[5], 16, "%u", r.mah); u[5] = "mAh";
  if (r.path10 >= 10) snprintf(v[6], 16, "%d", (int)(r.mah / (r.path10 / 100.0f))); else strcpy(v[6], "--"); u[6] = "";
  if (r.lqMin != 255) { snprintf(v[7], 16, "%u", r.lqMin); u[7] = "%"; c[7] = qColor(r.lqMin); } else { strcpy(v[7], "--"); u[7] = ""; }
  if (r.vEnd100) { snprintf(v[8], 16, "%s", num(r.vEnd100 / 100.0f, 2)); u[8] = "V/c"; c[8] = r.vEnd100 >= 370 ? C_GREEN : (r.vEnd100 >= 350 ? C_YELLOW : C_RED); }
  else { strcpy(v[8], "--"); u[8] = ""; }
  const char *lab[9] = {"TIEMPO", "VEL. MÁX", "ALT. MÁX", "DIST. MÁX", "RECORRIDO", "CONSUMO", "mAh/km", "PEOR LQ", liveF ? "BATERÍA" : "BAT. FINAL"};
  const int16_t cw = w / 3, rh = (h - 54) / 3;
  for (int i = 0; i < 9; i++)
    stat(x + (i % 3) * cw, y + 38 + (i / 3) * rh, lab[i], v[i], u[i], c[i], &B612B20, &B612B13);
  text(x, y + h - 4, "Se guarda al desarmar. Los anteriores, en CUADERNO.", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ CUADERNO DE VUELOS
static void drawLOG(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[4][16];
  const uint8_t k = kindIdx();
  uint16_t rec = 0, month = 0;
  int thisMonth = -1, thisYear = -1;
  if (timeValid()) { time_t tt = time(nullptr); struct tm tm; localtime_r(&tt, &tm); thisMonth = tm.tm_mon; thisYear = tm.tm_year; }
  for (uint8_t i = 0; i < ST.nLog; i++) {
    const FlightRec *r = logAt(i);
    if (r->kind != k) continue;
    rec = max(rec, r->distMax);
    if (r->epoch && thisMonth >= 0) { time_t tt = r->epoch; struct tm tm; localtime_r(&tt, &tm); if (tm.tm_mon == thisMonth && tm.tm_year == thisYear) month++; }
  }
  const int16_t cw = w / 4;
  snprintf(b[0], 16, "%s", hhmm(ST.acSec[k]));
  snprintf(b[1], 16, "%u", ST.acFlights[k]);
  const char *u; snprintf(b[2], 16, "%s", distTxt(rec, &u));
  snprintf(b[3], 16, "%u", month);
  stat(x, y + 8, "HORAS", b[0], "", C_WHITE);
  stat(x + cw, y + 8, "VUELOS", b[1], "", C_WHITE);
  stat(x + 2 * cw, y + 8, "RÉCORD DIST.", rec ? b[2] : "--", rec ? u : "", C_TEAL);
  stat(x + 3 * cw, y + 8, "ESTE MES", thisMonth >= 0 ? b[3] : "--", "", C_WHITE);
  const int16_t ty = y + 66;
  const int16_t col[5] = {x, (int16_t)(x + w * 0.22f), (int16_t)(x + w * 0.42f), (int16_t)(x + w * 0.63f), (int16_t)(x + w * 0.82f)};
  const char *hd[5] = {"FECHA", "TIEMPO", "DIST.", "mAh", "LQ MÍN"};
  for (int i = 0; i < 5; i++) text(col[i], ty, hd[i], &B612R11, C_GREY);
  gfx->drawFastHLine(x, ty + 6, w, C_BORDER);
  const int rows = (y + h - 14 - (ty + 10)) / 22;
  int shown = 0;
  for (uint8_t i = 0; shown < rows; i++) {
    const FlightRec *r = logKind(i);
    if (!r) break;
    int16_t yy = ty + 28 + shown * 22;
    char c[16];
    text(col[0], yy, fmtDay(r->epoch), &B612R13, C_WHITE);
    text(col[1], yy, mss(r->sec), &B612R13, C_WHITE);
    const char *uu; const char *dv = distTxt(r->distMax, &uu); snprintf(c, sizeof(c), "%s %s", dv, uu);
    text(col[2], yy, r->distMax ? c : "--", &B612R13, C_WHITE);
    snprintf(c, sizeof(c), "%u", r->mah); text(col[3], yy, r->mah ? c : "--", &B612R13, C_WHITE);
    snprintf(c, sizeof(c), "%u %%", r->lqMin); text(col[4], yy, r->lqMin != 255 ? c : "--", &B612R13, qColor(r->lqMin == 255 ? -1 : r->lqMin));
    shown++;
  }
  if (!shown) text(x + w / 2, ty + 60, "Aún no hay vuelos de esta aeronave", &B612R13, C_GREY, AL_CENTER);
  text(x, y + h - 2, timeValid() ? "Se guardan los 24 últimos vuelos" : "Fecha: se pone al descargar la meteo con la zona WiFi", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ MANTENIMIENTO
struct MItem { const char *name; bool hours; uint16_t limit; };
static const MItem M_QUAD[4] = {{"Hélices", false, 40}, {"Rodamientos de motores", true, 20}, {"Tornillería del frame", false, 10}, {"Antena del receptor", false, 15}};
static const MItem M_VTOL[4] = {{"Hélices", false, 40}, {"Servos de tilt", false, 10}, {"Tornillería y bisagras", false, 10}, {"Rodamientos de motores", true, 20}};
static float maintFrac(uint8_t k, uint8_t i, float &used) {
  const MItem &m = (k ? M_QUAD : M_VTOL)[i];
  used = m.hours ? (ST.acSec[k] - ST.maintS[k][i]) / 3600.0f : (float)(ST.acFlights[k] - ST.maintF[k][i]);
  return used / m.limit;
}
static int maintWorst(uint8_t k, float &frac) {
  int wi = 0; frac = -1;
  for (int i = 0; i < 4; i++) { float u, f = maintFrac(k, i, u); if (f > frac) { frac = f; wi = i; } }
  return wi;
}
static void drawMAINT(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[40];
  const uint8_t k = kindIdx();
  const MItem *items = k ? M_QUAD : M_VTOL;
  text(x, y + 12, k ? "DRON 4 MOTORES" : "STALLION VTOL", &B612B13, C_WHITE);
  text(x + w, y + 12, "intervalos orientativos", &B612R11, C_GREY, AL_RIGHT);
  const int16_t rh = (h - 40) / 4, bx = x + w * 0.48f, bw = w * 0.27f;
  for (int i = 0; i < 4; i++) {
    int16_t yy = y + 30 + i * rh;
    float used, f = maintFrac(k, i, used);
    text(x, yy + 18, items[i].name, &B612B13, C_WHITE);
    if (items[i].hours) snprintf(b, sizeof(b), "%s / %u horas", num(used, 1), items[i].limit);
    else snprintf(b, sizeof(b), "%d / %u vuelos", (int)used, items[i].limit);
    text(x, yy + 36, b, &B612R11, C_GREY);
    uint16_t c = f >= 1 ? C_RED : (f >= 0.8f ? C_YELLOW : C_GREEN);
    gfx->fillRoundRect(bx, yy + 12, bw, 12, 3, C_KEY);
    int16_t fw = (int16_t)(min(f, 1.0f) * bw);
    if (fw > 2) gfx->fillRoundRect(bx, yy + 12, fw, 12, 3, c);
    text(bx, yy + 40, f >= 1 ? "CAMBIAR" : (f >= 0.8f ? "PRONTO" : "OK"), &B612B11, c);
    box(x + w - 70, yy + 6, 70, 30, C_KEY, C_LINE, 5);
    text(x + w - 35, yy + 26, "HECHO", &B612B11, C_LIGHT, AL_CENTER);
    addHit(x + w - 80, yy, 80, rh - 4, H_MAINT0 + i);
  }
  text(x, y + h - 2, "Toca HECHO cuando lo cambies o lo revises: el contador vuelve a cero.", &B612R11, C_GREY);
}

// ------------------------------------------------------------------ HANGAR
static void drawHANGAR(int16_t x, int16_t y, int16_t w, int16_t h) {
  char b[48];
  const bool wide = w > 600;
  const int16_t cw = wide ? (w - 8) / 2 : w, ch = wide ? h : (h - 8) / 2;
  for (int k = 1; k >= 0; k--) {
    const int idx = 1 - k;
    const int16_t cx0 = x + (wide ? idx * (cw + 8) : 0), cy0 = y + (wide ? 0 : idx * (ch + 8));
    const bool on = kindIdx() == k;
    box(cx0, cy0, cw, ch, C_PANEL, on ? C_TEAL : C_BORDER, 8);
    addHit(cx0, cy0, cw, ch, H_HANG0 + k);
    // dibujo
    const float ix = cx0 + 62, iy = cy0 + ch / 2 - 10;
    if (k == 1) {
      thickLine(ix - 30, iy - 30, ix + 30, iy + 30, C_TEAL, 4); thickLine(ix + 30, iy - 30, ix - 30, iy + 30, C_TEAL, 4);
      for (int i = 0; i < 4; i++) gfx->drawCircle(ix + (i % 2 ? 30 : -30), iy + (i / 2 ? 30 : -30), 17, C_TEAL);
      gfx->fillRect(ix - 9, iy - 9, 19, 19, C_TEAL);
    } else {
      gfx->fillRect(ix - 48, iy - 6, 96, 10, C_TEAL);
      gfx->fillRect(ix - 4, iy - 34, 9, 66, C_TEAL);
      gfx->fillRect(ix - 18, iy + 28, 37, 6, C_TEAL);
      gfx->drawCircle(ix - 26, iy - 14, 13, C_TEAL); gfx->drawCircle(ix + 26, iy - 14, 13, C_TEAL);
    }
    const int16_t tx = cx0 + 130;
    text(tx, cy0 + 22, "MODELO", &B612R11, C_GREY);
    if (on) text(cx0 + cw - 12, cy0 + 22, "EN USO", &B612B11, C_TEAL, AL_RIGHT);
    text(tx, cy0 + 48, k ? "DRON 4 MOTORES" : "STALLION VTOL", &B612B20, C_WHITE);
    stat(tx, cy0 + 70, "HORAS", hhmm(ST.acSec[k]), "", C_WHITE, &B612B16);
    snprintf(b, sizeof(b), "%u", ST.acFlights[k]);
    stat(tx + 80, cy0 + 70, "VUELOS", b, "", C_WHITE, &B612B16);
    stat(tx + 160, cy0 + 70, "ÚLTIMO", ST.acLast[k] ? ago(ST.acLast[k]) : (ST.acFlights[k] ? "sin fecha" : "--"), "", C_WHITE, &B612B13);
    float f; int wi = maintWorst(k, f);
    const MItem &m = (k ? M_QUAD : M_VTOL)[wi];
    if (f >= 0.8f) { snprintf(b, sizeof(b), "Toca revisar: %s", m.name); advice(tx, cy0 + ch - 44, cx0 + cw - 12 - tx, 30, b, f >= 1 ? C_WHITE : C_YELLOW, f >= 1 ? C_RED_BG : C_AMBER_BG); }
    else advice(tx, cy0 + ch - 44, cx0 + cw - 12 - tx, 30, "Mantenimiento al día", C_GREEN, C_GREEN_BG);
  }
}

// ------------------------------------------------------------------ despacho
static bool xFull() { return U.xpage == XP_RESCUE || U.xpage == XP_OBS || U.xpage == XP_RACE; }
static const char *xTitle(XPage p) {
  switch (p) {
    case XP_RADAR: return "RADAR · VUELTA A CASA";
    case XP_RESCUE: return "RESCATE";
    case XP_OBS: return "OBSERVADOR";
    case XP_RACE: return "CRONÓMETRO DE CARRERAS";
    case XP_VTOL: return "ASISTENTE DE TRANSICIÓN";
    case XP_GRAPHS: return "GRÁFICAS EN VIVO";
    case XP_BATT: return "BATERÍA INTELIGENTE";
    case XP_BHEALTH: return "SALUD DE LA BATERÍA";
    case XP_COVER: return "COBERTURA DEL ENLACE";
    case XP_CHECK: return "CHECKLIST PRE-VUELO";
    case XP_SUMMARY: return "RESUMEN DEL VUELO";
    case XP_LOG: return "CUADERNO DE VUELOS";
    case XP_MAINT: return "MANTENIMIENTO";
    case XP_HANGAR: return "HANGAR";
    default: return "";
  }
}
static void drawX(int16_t x, int16_t y, int16_t w, int16_t h) {
  switch (U.xpage) {
    case XP_RADAR: drawRADAR(x, y, w, h); break;
    case XP_VTOL: drawVTOL(x, y, w, h); break;
    case XP_GRAPHS: drawGRAPHS(x, y, w, h); break;
    case XP_BATT: drawBATT(x, y, w, h); break;
    case XP_BHEALTH: drawBHEALTH(x, y, w, h); break;
    case XP_COVER: drawCOVER(x, y, w, h); break;
    case XP_CHECK: drawCHECK(x, y, w, h); break;
    case XP_SUMMARY: drawSUMMARY(x, y, w, h); break;
    case XP_LOG: drawLOG(x, y, w, h); break;
    case XP_MAINT: drawMAINT(x, y, w, h); break;
    case XP_HANGAR: drawHANGAR(x, y, w, h); break;
    default: break;
  }
}
