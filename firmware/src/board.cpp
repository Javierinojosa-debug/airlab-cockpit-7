#include "board.h"
#include <Wire.h>
#include <esp32s3/rom/cache.h>

// ---- I2C compartido (expansor CH422G y táctil GT911) ----
#define I2C_SDA 8
#define I2C_SCL 9
#define TOUCH_INT 4

// CH422G: 0x24 = registro de modo, 0x38 = salidas EXIO0..7
#define CH422G_MODE 0x24
#define CH422G_OUT 0x38
#define EXIO_TP_RST (1 << 1)
#define EXIO_BL (1 << 2)
#define EXIO_LCD_RST (1 << 3)
#define EXIO_SD_CS (1 << 4)

static uint8_t gtAddr = 0x5D;

static void ch422gWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// ---- Panel RGB (pines de la Waveshare ESP32-S3-Touch-LCD-7) ----
static Arduino_ESP32RGBPanel *rgbpanel = new Arduino_ESP32RGBPanel(
    5 /* DE */, 3 /* VSYNC */, 46 /* HSYNC */, 7 /* PCLK */,
    1 /* R0 */, 2 /* R1 */, 42 /* R2 */, 41 /* R3 */, 40 /* R4 */,
    39 /* G0 */, 0 /* G1 */, 45 /* G2 */, 48 /* G3 */, 47 /* G4 */, 21 /* G5 */,
    14 /* B0 */, 38 /* B1 */, 18 /* B2 */, 17 /* B3 */, 10 /* B4 */,
    0 /* hsync_polarity */, 8 /* hsync_front_porch */, 4 /* hsync_pulse_width */, 8 /* hsync_back_porch */,
    0 /* vsync_polarity */, 8 /* vsync_front_porch */, 4 /* vsync_pulse_width */, 8 /* vsync_back_porch */,
    1 /* pclk_active_neg */, 12000000 /* prefer_speed: 12 MHz, menos carga en la PSRAM */);

static Arduino_RGB_Display *panel = new Arduino_RGB_Display(SCREEN_W, SCREEN_H, rgbpanel, 0 /* rotación */, true /* auto_flush */);

Arduino_Canvas *gfx = new Arduino_Canvas(SCREEN_W, SCREEN_H, panel);

static bool gtWriteReg(uint16_t reg, uint8_t val) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8);
  Wire.write(reg & 0xFF);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool gtReadRegs(uint16_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(gtAddr);
  Wire.write(reg >> 8);
  Wire.write(reg & 0xFF);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)gtAddr, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool boardBegin() {
  Wire.begin(I2C_SDA, I2C_SCL, 400000);

  // Expansor: salidas activas. Primero táctil y LCD en reset, con la línea INT del GT911 a nivel bajo
  // (así el GT911 arranca en la dirección 0x5D).
  ch422gWrite(CH422G_MODE, 0x01);
  pinMode(TOUCH_INT, OUTPUT);
  digitalWrite(TOUCH_INT, LOW);
  ch422gWrite(CH422G_OUT, EXIO_SD_CS);
  delay(20);
  ch422gWrite(CH422G_OUT, EXIO_SD_CS | EXIO_LCD_RST | EXIO_TP_RST);
  delay(60);
  pinMode(TOUCH_INT, INPUT);
  delay(50);

  if (!gfx->begin()) {
    Serial.println("[pantalla] no se pudo iniciar el lienzo (¿PSRAM activa?)");
    return false;
  }
  gfx->fillScreen(0x0000);
  gfx->flush();

  // Retroiluminación encendida
  ch422gWrite(CH422G_OUT, EXIO_SD_CS | EXIO_LCD_RST | EXIO_TP_RST | EXIO_BL);

  // Táctil: probar 0x5D y, si no responde, 0x14
  uint8_t id[4];
  if (!gtReadRegs(0x8140, id, 4)) {
    gtAddr = 0x14;
    if (!gtReadRegs(0x8140, id, 4)) {
      Serial.println("[táctil] GT911 no responde");
    }
  }
  Serial.printf("[táctil] GT911 en 0x%02X\n", gtAddr);
  return true;
}

bool touchRead(int16_t &x, int16_t &y) {
  uint8_t st;
  if (!gtReadRegs(0x814E, &st, 1)) return false;
  bool pressed = false;
  if (st & 0x80) {
    uint8_t n = st & 0x0F;
    if (n > 0) {
      uint8_t p[4];
      if (gtReadRegs(0x8150, p, 4)) {
        x = p[0] | (p[1] << 8);
        y = p[2] | (p[3] << 8);
        if (x >= 0 && x < SCREEN_W && y >= 0 && y < SCREEN_H) pressed = true;
      }
    }
    gtWriteReg(0x814E, 0);
  }
  return pressed;
}

// Copia al panel solo un rectángulo del lienzo. Copiar la pantalla entera (768 KB) en cada
// imagen satura la PSRAM y hace temblar la imagen del panel RGB.
void flushRect(int16_t x, int16_t y, int16_t w, int16_t h) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > SCREEN_W) w = SCREEN_W - x;
  if (y + h > SCREEN_H) h = SCREEN_H - y;
  if (w <= 0 || h <= 0) return;
  uint16_t *src = gfx->getFramebuffer();
  uint16_t *dst = panel->getFramebuffer();
  if (!src || !dst) return;
  for (int16_t r = 0; r < h; r++) {
    memcpy(dst + (y + r) * SCREEN_W + x, src + (y + r) * SCREEN_W + x, w * 2);
  }
  Cache_WriteBack_Addr((uint32_t)(uintptr_t)(dst + y * SCREEN_W + x), ((h - 1) * SCREEN_W + w) * 2);
}
