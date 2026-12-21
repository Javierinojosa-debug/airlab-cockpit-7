// Mapa offline: teselas JPEG del IGN grabadas en la partición «map» (ver scripts/build_map.py).
#pragma once
#include <Arduino.h>

enum MapLayer : uint8_t { ML_ORTO = 0, ML_TOPO = 1 };

bool mapBegin();                       // lee la cabecera y el índice; false si no hay mapa
uint16_t mapTileCount();
uint8_t mapZoomMin();
uint8_t mapZoomMax();
bool mapHasLayer(uint8_t layer);
double mapCenterLat();
double mapCenterLon();

// Posición en píxeles "mundo" (Web Mercator, teselas de 256) al zoom z
void mapProject(double lat, double lon, uint8_t z, double &px, double &py);
// Metros por píxel en esa latitud y zoom
double mapMetersPerPixel(double lat, uint8_t z);

// Pinta el mapa en el lienzo (búfer RGB565 de ancho fbw), recortado al rectángulo x,y,w,h,
// con el punto (lat, lon) en el centro. Devuelve cuántas teselas faltaban.
uint16_t mapDraw(uint16_t *fb, int16_t fbw, int16_t x, int16_t y, int16_t w, int16_t h,
                 double lat, double lon, uint8_t z, uint8_t layer);
