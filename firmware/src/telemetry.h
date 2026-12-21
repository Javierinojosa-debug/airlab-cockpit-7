// Telemetría MAVLink recibida por WiFi (UDP 14550) desde el Backpack de la TX15.
#pragma once
#include <Arduino.h>

enum VehicleKind : uint8_t { VK_UNKNOWN = 0, VK_VTOL = 1, VK_QUAD = 2 };
enum Protocol : uint8_t { PR_NONE = 0, PR_MAVLINK = 1, PR_CRSF = 2 };   // MAVLink (ArduPilot) o CRSF (Betaflight)

struct Telem {
  // Latido
  uint32_t tHeartbeat = 0;
  uint8_t sysid = 0;
  uint8_t mavType = 0;
  VehicleKind detected = VK_UNKNOWN;
  bool isCopterFw = false;      // firmware ArduCopter
  uint32_t customMode = 0;
  bool armed = false;
  char mode[16] = "---";
  char modeSub[24] = "";   // aclaración del modo (CRSF), p. ej. "airmode activado"
  bool vtolMode = false;        // modos Q de ArduPlane

  // Actitud y vuelo
  uint32_t tAttitude = 0;
  float roll = 0, pitch = 0, yaw = 0;        // grados
  uint32_t tHud = 0;
  float airspeed = 0, groundspeed = 0, climb = 0;
  int16_t heading = 0;
  uint16_t throttle = 0;
  float altRel = 0;                          // m sobre casa
  // Posición
  uint32_t tPos = 0;
  int32_t lat = 0, lon = 0;
  bool hasHome = false;
  int32_t homeLat = 0, homeLon = 0;
  float homeDist = 0, homeBearing = 0;       // m, grados
  // GPS
  uint32_t tGps = 0;
  uint8_t fixType = 0, sats = 0;
  float hdop = 99;
  float cog = 0;                             // grados
  // Energía
  uint32_t tSys = 0;
  float voltage = 0, current = 0;
  int8_t batteryPct = -1;
  int32_t mahUsed = -1;
  uint32_t sensorsPresent = 0, sensorsHealth = 0;
  float vcc = 0, vservo = 0;                 // POWER_STATUS (V)
  // Enlace
  uint32_t tRadio = 0;
  uint8_t rssi = 0, remrssi = 0, noise = 0;
  uint16_t rxErrors = 0;
  // Varios
  uint32_t tVibe = 0;
  float vibe[3] = {0, 0, 0};
  uint32_t tWind = 0;
  float windDir = 0, windSpeed = 0;         // grados (de dónde viene), m/s
  uint32_t tEkf = 0;
  float ekfVel = 0, ekfPosH = 0, ekfPosV = 0, ekfCompass = 0;
  uint32_t tEsc = 0;
  uint16_t escRpm[4] = {0, 0, 0, 0};
  uint8_t escTemp[4] = {0, 0, 0, 0};
  float escCurrent[4] = {0, 0, 0, 0};
  // Mensajes de texto del autopiloto
  uint32_t tText = 0;
  uint8_t textSeverity = 6;
  char text[51] = "";
  // Estadísticas
  uint32_t tLastRx = 0;
  Protocol protocol = PR_NONE;
  uint8_t lqUp = 0, lqDown = 0;            // CRSF: calidad de enlace %
  int8_t snrUp = 0;
  int16_t rssiDbm = 0;                     // CRSF: RSSI de subida en dBm (negativo)
  uint32_t crsfCount[6] = {0, 0, 0, 0, 0, 0};   // enlace, batería, actitud, modo, GPS, altura/vario
  uint32_t udpPackets = 0, udpBytes = 0;   // todo lo que llega al 14550, sea MAVLink o no
  uint32_t tUdp = 0;
  uint32_t msgsTotal = 0;
  uint16_t msgsPerSec = 0;
  uint16_t rateHistory[60] = {0};
  uint8_t rateIdx = 0;
  char sourceIp[16] = "";
};

extern Telem T;

void telemetryBegin();          // abre UDP 14550 (llamar cuando haya WiFi)
void telemetryLoop();
bool telemetryPortOpen();      // puerto UDP 14550 abierto
#include <IPAddress.h>
extern IPAddress backpackIp;   // IP del Backpack por mDNS (elrs_txbp.local)           // leer paquetes y enviar latido
bool linkAlive();               // datos en los últimos 3 s
inline bool fresh(uint32_t t, uint32_t ms = 3000) { return t && (millis() - t) < ms; }
