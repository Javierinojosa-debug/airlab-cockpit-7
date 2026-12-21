// Placa Waveshare ESP32-S3-Touch-LCD-7: panel RGB 800x480, expansor CH422G y táctil GT911.
#pragma once
#include <Arduino.h>
#include <Arduino_GFX_Library.h>

#define SCREEN_W 800
#define SCREEN_H 480

extern Arduino_Canvas *gfx;   // lienzo en PSRAM; se vuelca al panel con gfx->flush()

bool boardBegin();            // pantalla, retroiluminación y táctil
bool touchRead(int16_t &x, int16_t &y);  // true si hay un dedo en la pantalla
void flushRect(int16_t x, int16_t y, int16_t w, int16_t h);  // vuelca una zona del lienzo al panel
