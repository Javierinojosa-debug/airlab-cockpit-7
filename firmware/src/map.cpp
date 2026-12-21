#include "map.h"
#include <esp_partition.h>
#include <JPEGDEC.h>

namespace {

struct __attribute__((packed)) Header {
  char magic[4];
  uint16_t version, count;
  double lat, lon;
  uint8_t zmin, zmax, layers, r0;
  uint32_t r1;
};
struct __attribute__((packed)) Entry {
  uint8_t layer, z;
  uint16_t pad;
  uint32_t x, y, off, len;
};

const esp_partition_t *part = nullptr;
Header hdr;
Entry *tileIndex = nullptr;
uint8_t *jpgBuf = nullptr;
const uint32_t JPG_MAX = 96 * 1024;

// Caché de teselas ya decodificadas (256x256 RGB565 en PSRAM)
const int CACHE_N = 16;
struct Slot { int32_t entry = -1; uint32_t used = 0; uint16_t *px = nullptr; };
Slot cache[CACHE_N];
uint32_t useClock = 0;
const uint16_t C_EMPTY = 0x10A3;   // fondo de tesela que falta
const uint16_t C_EMPTY_GRID = 0x2124;

JPEGDEC jpeg;

int onJpegDraw(JPEGDRAW *d) {
  uint16_t *dst = (uint16_t *)d->pUser;
  for (int r = 0; r < d->iHeight; r++) {
    int yy = d->y + r;
    if (yy >= 256) break;
    int w = d->iWidth;
    if (d->x + w > 256) w = 256 - d->x;
    memcpy(dst + yy * 256 + d->x, d->pPixels + r * d->iWidth, w * 2);
  }
  return 1;
}

int32_t findEntry(uint8_t layer, uint8_t z, uint32_t x, uint32_t y) {
  for (uint16_t i = 0; i < hdr.count; i++) {
    const Entry &e = tileIndex[i];
    if (e.layer == layer && e.z == z && e.x == x && e.y == y) return i;
  }
  return -1;
}

uint16_t *tilePixels(int32_t entry) {
  for (auto &s : cache) if (s.entry == entry) { s.used = ++useClock; return s.px; }
  Slot *v = &cache[0];
  for (auto &s : cache) if (s.used < v->used) v = &s;
  if (!v->px) v->px = (uint16_t *)ps_malloc(256 * 256 * 2);
  if (!v->px) return nullptr;
  const Entry &e = tileIndex[entry];
  if (e.len > JPG_MAX || esp_partition_read(part, e.off, jpgBuf, e.len) != ESP_OK) return nullptr;
  v->entry = -1;
  for (int i = 0; i < 256 * 256; i++) v->px[i] = C_EMPTY;
  if (!jpeg.openRAM(jpgBuf, e.len, onJpegDraw)) return nullptr;
  jpeg.setPixelType(RGB565_LITTLE_ENDIAN);
  jpeg.setUserPointer(v->px);
  jpeg.decode(0, 0, 0);
  jpeg.close();
  v->entry = entry;
  v->used = ++useClock;
  return v->px;
}

}  // namespace

bool mapBegin() {
  part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "map");
  if (!part) return false;
  if (esp_partition_read(part, 0, &hdr, sizeof(hdr)) != ESP_OK) return false;
  if (memcmp(hdr.magic, "AMAP", 4) != 0 || hdr.version != 1 || hdr.count == 0) { hdr.count = 0; return false; }
  tileIndex = (Entry *)ps_malloc(sizeof(Entry) * hdr.count);
  jpgBuf = (uint8_t *)ps_malloc(JPG_MAX);
  if (!tileIndex || !jpgBuf) { hdr.count = 0; return false; }
  if (esp_partition_read(part, sizeof(Header), tileIndex, sizeof(Entry) * hdr.count) != ESP_OK) { hdr.count = 0; return false; }
  return true;
}

uint16_t mapTileCount() { return part ? hdr.count : 0; }
uint8_t mapZoomMin() { return hdr.zmin; }
uint8_t mapZoomMax() { return hdr.zmax; }
bool mapHasLayer(uint8_t layer) { return mapTileCount() && (hdr.layers & (1 << layer)); }
double mapCenterLat() { return mapTileCount() ? hdr.lat : 37.2374; }
double mapCenterLon() { return mapTileCount() ? hdr.lon : -5.1033; }

void mapProject(double lat, double lon, uint8_t z, double &px, double &py) {
  const double n = 256.0 * (double)(1UL << z);
  px = (lon + 180.0) / 360.0 * n;
  const double lr = lat * M_PI / 180.0;
  py = (1.0 - log(tan(lr) + 1.0 / cos(lr)) / M_PI) / 2.0 * n;
}

double mapMetersPerPixel(double lat, uint8_t z) {
  return 156543.03392 * cos(lat * M_PI / 180.0) / (double)(1UL << z);
}

uint16_t mapDraw(uint16_t *fb, int16_t fbw, int16_t x, int16_t y, int16_t w, int16_t h,
                 double lat, double lon, uint8_t z, uint8_t layer) {
  double cx, cy;
  mapProject(lat, lon, z, cx, cy);
  const int64_t left = (int64_t)floor(cx) - w / 2, top = (int64_t)floor(cy) - h / 2;
  const int64_t tx0 = left >> 8, ty0 = top >> 8;
  const int64_t tx1 = (left + w - 1) >> 8, ty1 = (top + h - 1) >> 8;
  uint16_t missing = 0;
  for (int64_t ty = ty0; ty <= ty1; ty++) {
    for (int64_t tx = tx0; tx <= tx1; tx++) {
      // Parte de esta tesela que cae dentro del rectángulo
      const int64_t sx0 = tx * 256, sy0 = ty * 256;
      const int16_t dx0 = (int16_t)max<int64_t>(0, sx0 - left), dy0 = (int16_t)max<int64_t>(0, sy0 - top);
      const int16_t dx1 = (int16_t)min<int64_t>(w, sx0 + 256 - left), dy1 = (int16_t)min<int64_t>(h, sy0 + 256 - top);
      if (dx1 <= dx0 || dy1 <= dy0) continue;
      int32_t e = (tx >= 0 && ty >= 0 && mapTileCount()) ? findEntry(layer, z, (uint32_t)tx, (uint32_t)ty) : -1;
      uint16_t *px = e >= 0 ? tilePixels(e) : nullptr;
      for (int16_t r = dy0; r < dy1; r++) {
        uint16_t *dst = fb + (y + r) * fbw + x + dx0;
        const int srow = (int)(top + r - sy0), scol = (int)(left + dx0 - sx0);
        if (px) {
          memcpy(dst, px + srow * 256 + scol, (dx1 - dx0) * 2);
        } else {
          // Cuadrícula oscura donde no hay mapa
          for (int16_t c = 0; c < dx1 - dx0; c++)
            dst[c] = ((srow & 63) == 0 || ((scol + c) & 63) == 0) ? C_EMPTY_GRID : C_EMPTY;
        }
      }
      if (!px) missing++;
    }
  }
  return missing;
}
