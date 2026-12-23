// AIRLAB Cockpit & Maintenance · pantalla de telemetría para Waveshare ESP32-S3-Touch-LCD-7
// Escucha la telemetría MAVLink del Backpack ELRS de la TX15 (UDP 14550) y la pinta
// como una cabina: PFD fijo + páginas ND, MAPA, METEO, ENG, ELEC, NAV, LINK, MANT y AJUST,
// y 14 pantallas más en el menú MÁS (radar, rescate, batería, cuaderno...).
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <Preferences.h>
#include "board.h"
#include "telemetry.h"
#include "ui.h"
#include "map.h"
#include "weather.h"
#include <time.h>

static WiFiManager wm;
// Campos extra en la página de configuración: zona WiFi del móvil para meteo y ADS-B
static WiFiManagerParameter pHsSsid("hs_ssid", "Zona WiFi del móvil para meteo y ADS-B (opcional)", "", 32);
static WiFiManagerParameter pHsPass("hs_pass", "Contraseña de esa zona WiFi (vacío = no cambiar)", "", 64, "type='password'");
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
  prefs.getString("hs_ssid", S.hsSsid, sizeof(S.hsSsid));
  prefs.getString("hs_pass", S.hsPass, sizeof(S.hsPass));
  FL.totalSec = prefs.getULong("tot", 0);
  FL.last[0] = prefs.getULong("f0", 0);
  FL.last[1] = prefs.getULong("f1", 0);
  FL.last[2] = prefs.getULong("f2", 0);
  S.packMah = prefs.getUShort("pack", 1500);
  // Registro de vuelos, cobertura, mantenimiento y última posición (pantallas del menú MÁS)
  if (prefs.getBytesLength("store") == sizeof(Store)) {
    Store tmp;
    prefs.getBytes("store", &tmp, sizeof(Store));
    if (tmp.ver == 2) ST = tmp;
  }
  prefs.end();
}

static void saveSettings() {
  prefs.begin("airlab", false);
  prefs.putUChar("ac", S.acOverride);
  prefs.putBool("pin", S.pinned);
  prefs.putUChar("cells2", S.cells);
  prefs.putUChar("mz", S.mapZoom);
  prefs.putUChar("ml", S.mapLayer);
  prefs.putString("hs_ssid", S.hsSsid);
  prefs.putString("hs_pass", S.hsPass);
  prefs.putUShort("pack", S.packMah);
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

static void saveStore() {
  prefs.begin("airlab", false);
  prefs.putBytes("store", &ST, sizeof(Store));
  prefs.end();
  U.storeDirty = false;
}

// Hora por internet (para fechar los vuelos). Sin internet, el reloj sigue hasta apagar.
static void syncTime(uint32_t waitMs) {
  configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "pool.ntp.org", "time.google.com");
  uint32_t t0 = millis();
  while (time(nullptr) < 1700000000 && millis() - t0 < waitMs) delay(100);
}

static void saveSettings();
static void onParamsSaved() {
  const char *s = pHsSsid.getValue(), *p = pHsPass.getValue();
  strlcpy(S.hsSsid, s ? s : "", sizeof(S.hsSsid));
  if (p && p[0]) strlcpy(S.hsPass, p, sizeof(S.hsPass));
  if (!S.hsSsid[0]) S.hsPass[0] = 0;
  saveSettings();
  U.lastHop = 0;   // probar en cuanto se pueda
  Serial.printf("[meteo] zona WiFi del móvil: %s\n", S.hsSsid[0] ? S.hsSsid : "(ninguna)");
}

// Salto a la zona WiFi del móvil para descargar meteo y ADS-B, y vuelta a la red del Backpack.
// Solo con el dron desarmado: durante unos segundos no llega telemetría.
static void hopToHotspot() {
  if (!S.hsSsid[0] || !U.wifiConnected || U.portalActive) return;
  if (strcmp(WiFi.SSID().c_str(), S.hsSsid) == 0) { weatherRequestNow(); return; }   // ya estamos en ella
  String homeSsid = WiFi.SSID(), homePass = WiFi.psk();
  U.hopping = true;
  U.lastHop = millis();
  uiRender(R_BOTTOM);
  weatherPause(true);
  Serial.printf("[salto] %s -> %s\n", homeSsid.c_str(), S.hsSsid);
  WiFi.persistent(false);   // no tocar la red guardada (la del Backpack)
  WiFi.disconnect(false, false);
  WiFi.begin(S.hsSsid, S.hsPass);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(100);
  if (WiFi.status() == WL_CONNECTED) {
    syncTime(3000);
    bool ok = downloadNow();
    strlcpy(U.hopResult, ok ? "bien" : "sin internet en la zona WiFi", sizeof(U.hopResult));
  } else {
    strlcpy(U.hopResult, "no se encontró la zona WiFi", sizeof(U.hopResult));
  }
  WiFi.disconnect(false, false);
  WiFi.begin(homeSsid.c_str(), homePass.c_str());
  t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(100);
  WiFi.persistent(true);
  weatherPause(false);
  U.hopping = false;
  U.wifiConnected = false;   // el bucle vuelve a llamar a onWifiUp()
  Serial.printf("[salto] vuelta a %s: %s\n", homeSsid.c_str(), U.hopResult);
}

static void onWifiUp() {
  U.wifiConnected = true;
  WiFi.setSleep(false);   // sin ahorro de energía: si no, se pierden paquetes de difusión
  U.portalActive = false;
  strncpy(U.ssid, WiFi.SSID().c_str(), sizeof(U.ssid) - 1);
  strncpy(U.ip, WiFi.localIP().toString().c_str(), sizeof(U.ip) - 1);
  if (U.screen == SC_WIFI) U.screen = SC_CABINA;
  telemetryBegin();
  weatherRequestNow();
  if (!WiFi.SSID().startsWith("ExpressLRS")) syncTime(0);   // red con internet: la hora llega sola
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
  pHsSsid.setValue(S.hsSsid, 32);
  wm.addParameter(&pHsSsid);
  wm.addParameter(&pHsPass);
  wm.setSaveParamsCallback(onParamsSaved);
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

  // Meteo y ADS-B: salto automático cada 5 min con el dron desarmado (nunca en vuelo)
  if (S.hsSsid[0] && !T.armed && !U.armedSince && U.screen == SC_CABINA && U.wifiConnected && now > 20000 &&
      (!U.lastHop || now - U.lastHop > 5 * 60000UL)) {
    hopToHotspot();
    needFull = true;
  }

  // Guardar registro de vuelos y demás (como mucho cada 2 s)
  static uint32_t tStore = 0;
  if (U.storeDirty && now - tStore > 2000) { tStore = now; saveStore(); }

  // Táctil: una acción por toque
  if (now - tTouch > 30) {
    tTouch = now;
    int16_t x, y;
    bool down = touchRead(x, y);
    if (down && !touchDown) {
      UiAction a = uiTap(x, y);
      if (a == ACT_SAVE_SETTINGS) saveSettings();
      if (a == ACT_START_PORTAL) startPortal();
      if (a == ACT_HOP_NOW && !T.armed) hopToHotspot();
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
