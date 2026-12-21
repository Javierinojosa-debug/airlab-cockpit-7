#include "traffic.h"
#include <ArduinoJson.h>

Traffic TR;
static Traffic tmp;   // se rellena aparte y se copia de una vez para no pintar listas a medias

bool trafficParse(const char *json, size_t len, Traffic &out) {
  JsonDocument filter;
  JsonObject f = filter["ac"].add<JsonObject>();
  for (const char *k : {"hex", "flight", "r", "t", "lat", "lon", "alt_baro", "gs", "track"}) f[k] = true;
  JsonDocument doc;
  if (deserializeJson(doc, json, len, DeserializationOption::Filter(filter))) return false;
  JsonArray ac = doc["ac"];
  if (ac.isNull()) return false;
  out.n = 0;
  for (JsonObject a : ac) {
    if (out.n >= TRAFFIC_MAX) break;
    if (!a["lat"].is<float>() || !a["lon"].is<float>()) continue;
    Plane &p = out.p[out.n];
    strlcpy(p.hex, a["hex"] | "", sizeof(p.hex));
    const char *nm = a["flight"] | "";
    while (*nm == ' ') nm++;
    if (!*nm) nm = a["r"] | "";
    if (!*nm) nm = p.hex;
    strlcpy(p.name, nm, sizeof(p.name));
    for (int i = strlen(p.name) - 1; i >= 0 && p.name[i] == ' '; i--) p.name[i] = 0;
    strlcpy(p.type, a["t"] | "", sizeof(p.type));
    p.lat = a["lat"]; p.lon = a["lon"];
    if (a["alt_baro"].is<int>() || a["alt_baro"].is<float>()) p.altM = (int32_t)lroundf((float)a["alt_baro"] * 0.3048f);
    else p.altM = -1;   // "ground"
    p.gsKmh = (a["gs"] | 0.0f) * 1.852f;
    p.track = a["track"] | 0.0f;
    out.n++;
  }
  return true;
}

#ifdef ARDUINO_ARCH_ESP32
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

static bool getFrom(const char *url) {
  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(6);
  HTTPClient http;
  http.setTimeout(6000);
  http.setUserAgent("AIRLAB-Cockpit/1.0");
  if (!http.begin(client, url)) return false;
  int code = http.GET();
  if (code != 200) {
    snprintf(TR.error, sizeof(TR.error), code < 0 ? "sin internet" : "error HTTP %d", code);
    http.end();
    return false;
  }
  String body = http.getString();
  http.end();
  if (!trafficParse(body.c_str(), body.length(), tmp)) { strlcpy(TR.error, "respuesta no válida", sizeof(TR.error)); return false; }
  tmp.tFetch = millis();
  tmp.error[0] = 0;
  tmp.tTry = tmp.tFetch;
  TR = tmp;
  return true;
}

void trafficFetch(float lat, float lon) {
  // 15 millas náuticas (~28 km) alrededor del punto
  char url[128];
  TR.tTry = millis();
  snprintf(url, sizeof(url), "https://api.adsb.lol/v2/lat/%.4f/lon/%.4f/dist/15", lat, lon);
  if (getFrom(url)) return;
  snprintf(url, sizeof(url), "https://opendata.adsb.fi/api/v2/lat/%.4f/lon/%.4f/dist/15", lat, lon);
  getFrom(url);
}
#else
void trafficFetch(float, float) {}
#endif
