// Pantallas de AIRLAB Cockpit: PFD fijo + páginas ND, MAPA, METEO, ENG, ELEC, NAV, LINK, MANT y AJUST.
#pragma once
#include <Arduino.h>
#include "telemetry.h"

#define FW_VERSION "0.7.0"

enum Page : uint8_t { PG_ND = 0, PG_MAP, PG_METEO, PG_ENG, PG_ELEC, PG_NAV, PG_LINK, PG_MANT, PG_AJUST, PG_COUNT };
enum Screen : uint8_t { SC_CABINA = 0, SC_SELECT, SC_WIFI };
// Pantallas del menú MÁS (las teclas de abajo no cambian)
enum XPage : uint8_t { XP_NONE = 0, XP_RADAR, XP_RESCUE, XP_OBS, XP_RACE, XP_VTOL, XP_GRAPHS, XP_BATT, XP_BHEALTH,
                       XP_COVER, XP_CHECK, XP_SUMMARY, XP_LOG, XP_MAINT, XP_HANGAR, XP_COUNT };

// Registro de un vuelo (cuaderno, resumen, salud de la batería)
struct FlightRec {
  uint32_t epoch;     // fecha (0 = sin hora)
  uint16_t sec;       // duración
  uint16_t distMax;   // m
  uint16_t path10;    // recorrido en decenas de m
  uint16_t mah;       // consumo
  uint16_t vmax10;    // km/h x10
  uint16_t altMax;    // m
  uint16_t vEnd100;   // V/celda x100 al aterrizar
  uint8_t lqMin;      // % (255 = sin dato)
  uint8_t kind;       // 0 = VTOL, 1 = dron
  uint8_t ir;         // resistencia interna estimada, mOhm/celda (0 = sin dato)
  uint8_t pad;
};
static const uint8_t LOG_N = 24;
// Datos que se guardan en la memoria entre vuelos
struct Store {
  uint8_t ver = 2;
  uint8_t nLog = 0, headLog = 0, rValid = 0;
  FlightRec log[LOG_N];
  uint8_t cov[16][8];          // LQ medio por rumbo (16) y distancia (8) desde casa
  uint8_t covN[16][8];
  uint16_t acFlights[2] = {0, 0};
  uint32_t acSec[2] = {0, 0};
  uint32_t acLast[2] = {0, 0};
  uint16_t maintF[2][4];       // vuelos al hacer el último mantenimiento
  uint32_t maintS[2][4];       // segundos al hacer el último mantenimiento
  int32_t rLat = 0, rLon = 0;  // última posición buena (rescate)
  int16_t rAlt = 0;
  uint32_t rEpoch = 0;
};

struct Settings {
  uint8_t acOverride = 0;   // 0 = automático (lo dice el latido), 1 = VTOL, 2 = dron 4 motores
  bool pinned = true;       // PFD fijo a la izquierda
  uint8_t cells = 0;        // celdas de la batería (0 = automático por tensión)
  uint8_t mapZoom = 15;     // zoom del mapa
  uint8_t mapLayer = 0;     // 0 = ortofoto PNOA, 1 = topográfico MTN
  char hsSsid[33] = "";     // zona WiFi del móvil para descargar meteo y ADS-B
  char hsPass[65] = "";
  uint16_t packMah = 1500;  // capacidad de la batería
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
  XPage xpage = XP_NONE;              // pantalla del menú MÁS (NONE = la de la tecla)
  bool menuOpen = false;
  bool storeDirty = false;            // hay que guardar ST en la memoria
};

extern Settings S;
extern FlightLog FL;
extern UiState U;
extern Store ST;

// Acciones que el bucle principal debe atender tras un toque
enum UiAction : uint8_t { ACT_NONE = 0, ACT_SAVE_SETTINGS, ACT_START_PORTAL, ACT_HOP_NOW };

VehicleKind activeKind();
// Zonas de la pantalla que se redibujan por separado
enum : uint8_t { R_TOP = 1, R_PFD = 2, R_SD = 4, R_BOTTOM = 8, R_FULL = 0x80 };
void uiRender(uint8_t mask);
UiAction uiTap(int16_t x, int16_t y);
