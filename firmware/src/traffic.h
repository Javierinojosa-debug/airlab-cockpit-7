// Tráfico ADS-B cercano desde internet (adsb.lol; si falla, adsb.fi). Necesita que la pantalla
// tenga internet, por ejemplo en la zona WiFi del móvil.
#pragma once
#include <Arduino.h>

struct Plane {
  char hex[7];
  char name[10];        // indicativo o matrícula
  char type[5];         // tipo (A320, EC35...)
  float lat, lon;
  int32_t altM;         // altitud barométrica en metros (-1 = en tierra)
  float gsKmh, track;   // velocidad y rumbo
};

const uint8_t TRAFFIC_MAX = 40;
struct Traffic {
  Plane p[TRAFFIC_MAX];
  uint8_t n = 0;
  uint32_t tFetch = 0;  // millis() de la última lista buena
  uint32_t tTry = 0;
  char error[32] = "";
};
extern Traffic TR;

bool trafficParse(const char *json, size_t len, Traffic &out);   // separado para probarlo en el PC
void trafficFetch(float lat, float lon);                         // la llama la tarea de meteo
