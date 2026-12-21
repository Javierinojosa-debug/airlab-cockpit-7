// Meteorología en tiempo real (Open-Meteo, gratis y sin clave) cuando la pantalla tiene internet,
// por ejemplo conectada a la zona WiFi del móvil junto con el Backpack de la TX15.
#pragma once
#include <Arduino.h>

struct Weather {
  bool ok = false;
  uint32_t tFetch = 0;          // millis() de la última descarga buena
  uint32_t tTry = 0;            // millis() del último intento
  char error[40] = "";          // motivo del último fallo
  float lat = 0, lon = 0;       // punto consultado
  bool atDrone = false;         // true si se usó la posición GPS del dron
  float temp = 0, humidity = 0, precip = 0, cloud = 0, pressure = 0;
  float wind = 0, windDir = 0, gust = 0;   // km/h, grados (de dónde viene), km/h a 10 m
  float wind80 = 0;             // km/h a 80 m (hora actual)
  float gustMax3h = 0;          // racha máxima prevista en las próximas 3 h
  int precipProbMax3h = 0;      // % máximo de probabilidad de lluvia en 3 h
  int code = -1;                // código WMO del tiempo
};
extern Weather W;

void weatherBegin();                 // arranca la tarea que descarga cada 10 minutos
void weatherRequestNow();            // pide una descarga en cuanto se pueda
void weatherPause(bool p);           // detiene la tarea mientras la pantalla cambia de red
bool downloadNow();                  // descarga meteo y ADS-B ya (bloquea); true si algo fue bien
bool weatherParse(const char *json, size_t len);   // rellena W (separado para probarlo en el PC)
const char *weatherText(int code);   // descripción en español del código WMO
