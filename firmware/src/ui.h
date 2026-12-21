// Pantallas de AIRLAB Cockpit: PFD fijo + páginas ND, MAPA, METEO, ENG, ELEC, NAV, LINK, MANT y AJUST.
#pragma once
#include <Arduino.h>
#include "telemetry.h"

#define FW_VERSION "0.6.1"

enum Page : uint8_t { PG_ND = 0, PG_MAP, PG_METEO, PG_ENG, PG_ELEC, PG_NAV, PG_LINK, PG_MANT, PG_AJUST, PG_COUNT };
enum Screen : uint8_t { SC_CABINA = 0, SC_SELECT, SC_WIFI };

struct Settings {
  uint8_t acOverride = 0;   // 0 = automático (lo dice el latido), 1 = VTOL, 2 = dron 4 motores
  bool pinned = true;       // PFD fijo a la izquierda
  uint8_t cells = 0;        // celdas de la batería (0 = automático por tensión)
  uint8_t mapZoom = 15;     // zoom del mapa
  uint8_t mapLayer = 0;     // 0 = ortofoto PNOA, 1 = topográfico MTN
  char hsSsid[33] = "";     // zona WiFi del móvil para descargar meteo y ADS-B
  char hsPass[65] = "";
};

struct FlightLog {
  uint32_t totalSec = 0;
  uint32_t last[3] = {0, 0, 0};   // duración de los 3 últimos vuelos (s)
};

struct UiState {
  Page page = PG_ND;
  Screen screen = SC_CABINA;
  bool manual[2] = {false, false};    // comprobaciones manuales del prevuelo
  uint32_t armedSince = 0;            // millis() al armar (0 = desarmado)
  uint32_t lastFlightSec = 0;
  bool wifiConnected = false;
  char ssid[33] = "";
  char ip[16] = "";
  bool portalActive = false;
  bool hopping = false;               // saltando a la zona WiFi del móvil para descargar
  uint32_t lastHop = 0;               // millis() del último salto
  char hopResult[40] = "";            // resultado del último salto
};

extern Settings S;
extern FlightLog FL;
extern UiState U;

// Acciones que el bucle principal debe atender tras un toque
enum UiAction : uint8_t { ACT_NONE = 0, ACT_SAVE_SETTINGS, ACT_START_PORTAL, ACT_HOP_NOW };

VehicleKind activeKind();
// Zonas de la pantalla que se redibujan por separado
enum : uint8_t { R_TOP = 1, R_PFD = 2, R_SD = 4, R_BOTTOM = 8, R_FULL = 0x80 };
void uiRender(uint8_t mask);
UiAction uiTap(int16_t x, int16_t y);
