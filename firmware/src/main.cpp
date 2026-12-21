// AIRLAB Cockpit & Maintenance · pantalla de telemetría para Waveshare ESP32-S3-Touch-LCD-7
// Escucha la telemetría MAVLink del Backpack ELRS de la TX15 (UDP 14550) y la pinta
// como una cabina: PFD fijo + páginas ND, MAPA, METEO, ENG, ELEC, NAV, LINK, MANT y AJUST.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include "board.h"
#include "telemetry.h"
#include "ui.h"
#include "map.h"
#include "weather.h"

static WiFiManager wm;
static Preferences prefs;
static bool wasArmed = false;
static uint32_t tPfd = 0, tSd = 0, tSlow = 0, tTouch = 0, tWifiCheck = 0;
static bool needFull = true;
static bool touchDown = false;

static void loadSettings() {
  prefs.begin("airlab", true);
  S.acOverride = prefs.getUChar("ac", 0);
  S.pinned = prefs.getBool("pin", true);
  S.cells = prefs.getUChar("cells2", 0);   // clave nueva: por defecto automático
  S.mapZoom = prefs.getUChar("mz", 15);
  S.mapLayer = prefs.getUChar("ml", 0);
  FL.totalSec = prefs.getULong("tot", 0);
  FL.last[0] = prefs.getULong("f0", 0);
  FL.last[1] = prefs.getULong("f1", 0);
  FL.last[2] = prefs.getULong("f2", 0);
  prefs.end();
}

static void saveSettings() {
  prefs.begin("airlab", false);
  prefs.putUChar("ac", S.acOverride);
  prefs.putBool("pin", S.pinned);
  prefs.putUChar("cells2", S.cells);
  prefs.putUChar("mz", S.mapZoom);
  prefs.putUChar("ml", S.mapLayer);
  prefs.end();
}

static void saveFlight(uint32_t sec) {
  if (sec < 5) return;   // armados de banco muy cortos no cuentan
  FL.last[2] = FL.last[1];
  FL.last[1] = FL.last[0];
  FL.last[0] = sec;
  FL.totalSec += sec;
  prefs.begin("airlab", false);
  prefs.putULong("tot", FL.totalSec);
  prefs.putULong("f0", FL.last[0]);
  prefs.putULong("f1", FL.last[1]);
  prefs.putULong("f2", FL.last[2]);
  prefs.end();
}

static void onWifiUp() {
  U.wifiConnected = true;
  U.portalActive = false;
  strncpy(U.ssid, WiFi.SSID().c_str(), sizeof(U.ssid) - 1);
  strncpy(U.ip, WiFi.localIP().toString().c_str(), sizeof(U.ip) - 1);
  if (U.screen == SC_WIFI) U.screen = SC_CABINA;
  telemetryBegin();
  weatherRequestNow();
  Serial.printf("[wifi] conectado a %s · IP %s\n", U.ssid, U.ip);
}

static void startPortal() {
  U.portalActive = true;
  U.screen = SC_WIFI;
  uiRender(R_FULL);
  wm.startConfigPortal("AIRLAB-Pantalla");   // no bloquea: se atiende con wm.process()
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nAIRLAB Cockpit " FW_VERSION);
  loadSettings();

  if (!boardBegin()) {
    Serial.println("[placa] fallo al iniciar la pantalla");
  }
  weatherBegin();
  if (mapBegin()) Serial.printf("[mapa] %u teselas, zoom %u-%u\n", mapTileCount(), mapZoomMin(), mapZoomMax());
  else Serial.println("[mapa] sin mapa grabado");

  // Dedo en la pantalla al encender = borrar redes WiFi guardadas
  int16_t tx, ty;
  uint32_t t0 = millis();
  bool held = true;
  while (millis() - t0 < 1500) {
    if (!touchRead(tx, ty)) { held = false; break; }
    delay(50);
  }
  if (held) {
    Serial.println("[wifi] borrando redes guardadas");
    wm.resetSettings();
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);   // menos latencia en UDP
  wm.setConfigPortalBlocking(false);
  wm.setConnectTimeout(15);
  wm.setTitle("AIRLAB Cockpit");
  U.screen = SC_WIFI;
  uiRender(R_FULL);
  if (wm.autoConnect("AIRLAB-Pantalla")) {
    onWifiUp();
  } else {
    U.portalActive = true;
    U.screen = SC_WIFI;
  }
}

void loop() {
  uint32_t now = millis();
  // Portal de configuración: al guardar una red nueva y conectarse, volver a la cabina.
  // (Si la pantalla ya estaba conectada a otra red, el chequeo de abajo no lo detecta.)
  if (wm.process() || (U.portalActive && !wm.getConfigPortalActive() && WiFi.status() == WL_CONNECTED)) {
    onWifiUp();
    needFull = true;
  }

  if (now - tWifiCheck > 1000) {
    tWifiCheck = now;
    bool up = WiFi.status() == WL_CONNECTED;
    if (up && !U.wifiConnected) { onWifiUp(); needFull = true; }
    if (!up && U.wifiConnected) { U.wifiConnected = false; Serial.println("[wifi] desconectado"); }
  }

  telemetryLoop();

  // Cronómetro de vuelo: de armar a desarmar
  if (fresh(T.tHeartbeat, 5000)) {
    if (T.armed && !wasArmed) U.armedSince = now;
    if (!T.armed && wasArmed && U.armedSince) {
      U.lastFlightSec = (now - U.armedSince) / 1000;
      saveFlight(U.lastFlightSec);
      U.armedSince = 0;
    }
    wasArmed = T.armed;
  } else if (wasArmed && !fresh(T.tHeartbeat, 10000)) {
    // 10 s sin telemetría: se da el vuelo por terminado (dron apagado o fuera de alcance)
    if (U.armedSince) { U.lastFlightSec = (now - U.armedSince) / 1000; saveFlight(U.lastFlightSec); }
    U.armedSince = 0;
    wasArmed = false;
    T.armed = false;
  }

  // Táctil: una acción por toque
  if (now - tTouch > 30) {
    tTouch = now;
    int16_t x, y;
    bool down = touchRead(x, y);
    if (down && !touchDown) {
      UiAction a = uiTap(x, y);
      if (a == ACT_SAVE_SETTINGS) saveSettings();
      if (a == ACT_START_PORTAL) startPortal();
      needFull = true;   // repintar todo ya
    }
    touchDown = down;
  }

  // Redibujo por zonas para no saturar la PSRAM (si no, la imagen tiembla):
  // PFD 10 veces/s, página de la derecha 4 veces/s, barras 2 veces/s.
  uint8_t mask = 0;
  if (needFull) { mask = R_FULL; needFull = false; tPfd = tSd = tSlow = now; }
  else {
    if (now - tPfd >= 100) { tPfd = now; mask |= R_PFD; }
    if (now - tSd >= 250) { tSd = now; mask |= R_SD; }
    if (now - tSlow >= 500) { tSlow = now; mask |= R_TOP | R_BOTTOM; }
    if (U.screen != SC_CABINA) mask &= (R_TOP | R_BOTTOM);   // selección y WiFi: 2 veces/s
  }
  if (mask) uiRender(mask);
}
