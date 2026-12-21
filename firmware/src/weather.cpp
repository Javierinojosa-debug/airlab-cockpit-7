#include "weather.h"
#include <ArduinoJson.h>
#include "telemetry.h"
#include "map.h"
#include "traffic.h"

Weather W;

const char *weatherText(int c) {
  if (c == 0) return "Despejado";
  if (c == 1) return "Casi despejado";
  if (c == 2) return "Nubes y claros";
  if (c == 3) return "Cubierto";
  if (c == 45 || c == 48) return "Niebla";
  if (c >= 51 && c <= 57) return "Llovizna";
  if (c >= 61 && c <= 67) return "Lluvia";
  if (c >= 71 && c <= 77) return "Nieve";
  if (c >= 80 && c <= 82) return "Chubascos";
  if (c == 85 || c == 86) return "Chubascos de nieve";
  if (c >= 95) return "Tormenta";
  return "--";
}

bool weatherParse(const char *json, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, json, len)) { strncpy(W.error, "respuesta no válida", sizeof(W.error) - 1); return false; }
  JsonObject cur = doc["current"];
  if (cur.isNull()) { strncpy(W.error, "respuesta sin datos", sizeof(W.error) - 1); return false; }
  W.temp = cur["temperature_2m"] | 0.0f;
  W.humidity = cur["relative_humidity_2m"] | 0.0f;
  W.precip = cur["precipitation"] | 0.0f;
  W.cloud = cur["cloud_cover"] | 0.0f;
  W.pressure = cur["pressure_msl"] | 0.0f;
  W.wind = cur["wind_speed_10m"] | 0.0f;
  W.windDir = cur["wind_direction_10m"] | 0.0f;
  W.gust = cur["wind_gusts_10m"] | 0.0f;
  W.code = cur["weather_code"] | -1;
  JsonObject h = doc["hourly"];
  JsonArray w80 = h["wind_speed_80m"], g = h["wind_gusts_10m"], pp = h["precipitation_probability"];
  W.wind80 = w80.size() ? (w80[0] | 0.0f) : 0;
  W.gustMax3h = W.gust;
  W.precipProbMax3h = 0;
  for (size_t i = 0; i < 3 && i < g.size(); i++) W.gustMax3h = max(W.gustMax3h, g[i] | 0.0f);
  for (size_t i = 0; i < 3 && i < pp.size(); i++) W.precipProbMax3h = max(W.precipProbMax3h, (int)(pp[i] | 0));
  W.error[0] = 0;
  return true;
}

#ifdef ARDUINO_ARCH_ESP32
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ESPmDNS.h>

static volatile bool requestNow = true;
static volatile bool paused = false;
void weatherPause(bool p) { paused = p; }
void weatherRequestNow() { requestNow = true; }

// Punto de consulta: el dron si tiene GPS; si no, la casa; si no, el centro del mapa (Osuna)
static bool queryPoint(float &lat, float &lon) {
  bool drone = T.fixType >= 3 && fresh(T.tPos) && !(T.lat == 0 && T.lon == 0);
  if (drone) { lat = T.lat * 1e-7f; lon = T.lon * 1e-7f; }
  else if (T.hasHome) { lat = T.homeLat * 1e-7f; lon = T.homeLon * 1e-7f; }
  else { lat = mapCenterLat(); lon = mapCenterLon(); }
  return drone;
}

static void fetchOnce() {
  float lat, lon;
  bool drone = queryPoint(lat, lon);
  char url[420];
  snprintf(url, sizeof(url),
           "https://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f"
           "&current=temperature_2m,relative_humidity_2m,precipitation,weather_code,cloud_cover,pressure_msl,"
           "wind_speed_10m,wind_direction_10m,wind_gusts_10m"
           "&hourly=wind_speed_80m,wind_gusts_10m,precipitation_probability"
           "&wind_speed_unit=kmh&timezone=auto&forecast_hours=4",
           lat, lon);
  WiFiClientSecure client;
  client.setInsecure();          // solo lectura de datos públicos
  client.setTimeout(8);
  HTTPClient http;
  http.setTimeout(8000);
  W.tTry = millis();
  if (!http.begin(client, url)) { strncpy(W.error, "no se pudo abrir", sizeof(W.error) - 1); return; }
  int code = http.GET();
  if (code != 200) {
    snprintf(W.error, sizeof(W.error), code < 0 ? "sin internet" : "error HTTP %d", code);
    http.end();
    return;
  }
  String body = http.getString();
  http.end();
  if (weatherParse(body.c_str(), body.length())) {
    W.lat = lat; W.lon = lon; W.atDrone = drone;
    W.tFetch = millis();
    W.ok = true;
    Serial.printf("[meteo] %.0f km/h, rachas %.0f, %s\n", W.wind, W.gust, weatherText(W.code));
  }
}

static void weatherTask(void *) {
  static uint32_t tMdns = 0;
  static bool mdnsStarted = false;
  for (;;) {
    if (paused) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
    // En la red del Backpack no hay internet: no intentar descargas ni mDNS ahí (solo estorban
    // a la telemetría). Las descargas se hacen en los saltos a la zona WiFi del móvil.
    if (WiFi.status() == WL_CONNECTED && WiFi.SSID().startsWith("ExpressLRS")) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    // Buscar el Backpack por su nombre (elrs_txbp.local) mientras no llegue telemetría
    if (WiFi.status() == WL_CONNECTED && !fresh(T.tUdp, 3000) && millis() - tMdns > 8000) {
      tMdns = millis();
      if (!mdnsStarted) mdnsStarted = MDNS.begin("airlab-pantalla");
      static char bpHost[] = "elrs_txbp";
      IPAddress ip = MDNS.queryHost(bpHost, 1500);
      if ((uint32_t)ip != 0) {
        if ((uint32_t)ip != (uint32_t)backpackIp) Serial.printf("[backpack] elrs_txbp.local = %s\n", ip.toString().c_str());
        backpackIp = ip;
      }
    }
    const uint32_t now = millis();
    const uint32_t every = W.ok ? 10 * 60000UL : 60000UL;   // 10 min; si falla, reintenta al minuto
    if (WiFi.status() == WL_CONNECTED && (requestNow || !W.tTry || now - W.tTry > every)) {
      requestNow = false;
      fetchOnce();
    }
    // Tráfico ADS-B cada 10 s (cada 30 s si el último intento falló)
    const uint32_t tEvery = TR.error[0] ? 30000UL : 10000UL;
    if (WiFi.status() == WL_CONNECTED && (!TR.tTry || millis() - TR.tTry > tEvery)) {
      float lat, lon;
      queryPoint(lat, lon);
      trafficFetch(lat, lon);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

bool downloadNow() {
  const uint32_t w0 = W.tFetch, t0 = TR.tFetch;
  fetchOnce();
  float lat, lon;
  queryPoint(lat, lon);
  trafficFetch(lat, lon);
  return W.tFetch != w0 || TR.tFetch != t0;
}

void weatherBegin() {
  // En el núcleo 0 para que la descarga (HTTPS) no frene el dibujo ni la telemetría
  xTaskCreatePinnedToCore(weatherTask, "meteo", 16384, nullptr, 1, nullptr, 0);
}
#else
void weatherRequestNow() {}
void weatherPause(bool) {}
bool downloadNow() { return false; }
void weatherBegin() {}
#endif
