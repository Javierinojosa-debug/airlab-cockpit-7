// AIRLAB Cockpit & Maintenance · pantalla de telemetría para Waveshare ESP32-S3-Touch-LCD-7
// Escucha la telemetría MAVLink del Backpack ELRS de la TX15 (UDP 14550) y la pinta
// como una cabina: PFD fijo + páginas ND, ENG, ELEC, NAV, LINK, MANT y AJUST.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include "board.h"
#include "telemetry.h"
#include "ui.h"

static WiFiManager wm;
static Preferences prefs;
static bool wasArmed = false;
static uint32_t tRender = 0, tTouch = 0, tWifiCheck = 0;
static bool touchDown = false;

static void loadSettings() {
  prefs.begin("airlab", true);
  S.acOverride = prefs.getUChar("ac", 0);
  S.pinned = prefs.getBool("pin", true);
  S.cells = prefs.getUChar("cells", 6);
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
  prefs.putUChar("cells", S.cells);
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
  Serial.printf("[wifi] conectado a %s · IP %s\n", U.ssid, U.ip);
}

static void startPortal() {
  U.portalActive = true;
  U.screen = SC_WIFI;
  uiRender();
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
  uiRender();
  if (wm.autoConnect("AIRLAB-Pantalla")) {
    onWifiUp();
  } else {
    U.portalActive = true;
    U.screen = SC_WIFI;
  }
}

void loop() {
  uint32_t now = millis();
  wm.process();

  if (now - tWifiCheck > 1000) {
    tWifiCheck = now;
    bool up = WiFi.status() == WL_CONNECTED;
    if (up && !U.wifiConnected) onWifiUp();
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
      tRender = 0;   // repintar ya
    }
    touchDown = down;
  }

  if (now - tRender > 100) {   // ~10 imágenes por segundo
    tRender = now;
    uiRender();
  }
}
