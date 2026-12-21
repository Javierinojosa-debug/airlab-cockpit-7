#!/usr/bin/env python3
"""Descarga del IGN las teselas de la zona de Osuna (ortofoto PNOA y mapa topográfico MTN)
y las empaqueta en map.bin para grabarlo en la partición «map» de la pantalla.

Formato de map.bin (little endian):
  cabecera 32 B: "AMAP", u16 versión, u16 nº teselas, f64 lat centro, f64 lon centro,
                 u8 zoom mín, u8 zoom máx, u8 máscara de capas, u8 reservado, u32 reservado
  índice: por tesela 20 B -> u8 capa, u8 z, u16 0, u32 x, u32 y, u32 desplazamiento, u32 tamaño
  datos: JPEG baseline de 256x256 (lo que decodifica JPEGDEC en la placa)

Las teselas son del Instituto Geográfico Nacional, licencia CC BY 4.0 (scne.es / ign.es).
Si el IGN no responde, se genera un map.bin vacío y la compilación sigue adelante.
"""
import io, math, struct, sys, time, urllib.request
from concurrent.futures import ThreadPoolExecutor

from PIL import Image

OUT = sys.argv[1] if len(sys.argv) > 1 else "map.bin"
BUDGET = 0x4E0000 - 0x1000          # tamaño de la partición «map» menos margen
CENTER = (37.2374, -5.1033)         # Osuna (Plaza Mayor)

LAYERS = {
    0: ("PNOA", "https://www.ign.es/wmts/pnoa-ma?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0"
                "&LAYER=OI.OrthoimageCoverage&STYLE=default&TILEMATRIXSET=GoogleMapsCompatible"
                "&TILEMATRIX={z}&TILEROW={y}&TILECOL={x}&FORMAT=image/jpeg"),
    1: ("MTN", "https://www.ign.es/wmts/mapa-raster?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0"
               "&LAYER=MTN&STYLE=default&TILEMATRIXSET=GoogleMapsCompatible"
               "&TILEMATRIX={z}&TILEROW={y}&TILECOL={x}&FORMAT=image/jpeg"),
}
# zoom -> radio cubierto alrededor del centro (km)
ZOOMS = {12: 8.0, 13: 6.0, 14: 4.0, 15: 3.0, 16: 1.6, 17: 0.8}


def tile_of(lat, lon, z):
    n = 2 ** z
    x = (lon + 180) / 360 * n
    lr = math.radians(lat)
    y = (1 - math.log(math.tan(lr) + 1 / math.cos(lr)) / math.pi) / 2 * n
    return x, y


def tiles_for(z, radius_km):
    lat, lon = CENTER
    dlat = radius_km / 111.32
    dlon = radius_km / (111.32 * math.cos(math.radians(lat)))
    x0, y0 = tile_of(lat + dlat, lon - dlon, z)
    x1, y1 = tile_of(lat - dlat, lon + dlon, z)
    return [(x, y) for x in range(int(x0), int(x1) + 1) for y in range(int(y0), int(y1) + 1)]


def fetch(job):
    layer, z, x, y = job
    url = LAYERS[layer][1].format(z=z, x=x, y=y)
    for attempt in range(4):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "AIRLAB-Cockpit-mapa/1.0 (+https://airlab-cockpit.netlify.app)"})
            with urllib.request.urlopen(req, timeout=30) as r:
                data = r.read()
            img = Image.open(io.BytesIO(data)).convert("RGB")
            if img.size != (256, 256):
                img = img.resize((256, 256))
            return job, img
        except Exception as e:  # noqa: BLE001
            err = e
            time.sleep(1 + attempt)
    print(f"  falla {LAYERS[layer][0]} z{z} {x},{y}: {err}")
    return job, None


def pack(images, quality, zmax):
    entries, blobs = [], []
    for (layer, z, x, y), img in sorted(images.items()):
        if z > zmax:
            continue
        b = io.BytesIO()
        img.save(b, "JPEG", quality=quality, optimize=True, progressive=False, subsampling=2)
        blobs.append(b.getvalue())
        entries.append((layer, z, x, y))
    head = 32 + 20 * len(entries)
    out = bytearray()
    zs = [e[1] for e in entries] or [0]
    mask = 0
    for e in entries:
        mask |= 1 << e[0]
    out += b"AMAP" + struct.pack("<HHddBBBBI", 1, len(entries), CENTER[0], CENTER[1], min(zs), max(zs), mask, 0, 0)
    off = head
    idx = bytearray()
    for e, blob in zip(entries, blobs):
        idx += struct.pack("<BBHIIII", e[0], e[1], 0, e[2], e[3], off, len(blob))
        off += len(blob)
    out += idx
    for blob in blobs:
        out += blob
    return bytes(out), len(entries)


def main():
    jobs = [(layer, z, x, y) for layer in LAYERS for z, r in ZOOMS.items() for (x, y) in tiles_for(z, r)]
    print(f"mapa: descargando {len(jobs)} teselas del IGN")
    images = {}
    with ThreadPoolExecutor(6) as ex:
        for job, img in ex.map(fetch, jobs):
            if img is not None:
                images[job] = img
    print(f"mapa: {len(images)}/{len(jobs)} teselas descargadas")
    zmax = max(ZOOMS)
    data, n = b"", 0
    while zmax >= min(ZOOMS):
        for q in (72, 62, 52, 44):
            data, n = pack(images, q, zmax)
            print(f"mapa: calidad {q}, zoom hasta {zmax}: {n} teselas, {len(data) / 1e6:.2f} MB")
            if len(data) <= BUDGET:
                break
        if len(data) <= BUDGET:
            break
        zmax -= 1
    if len(data) > BUDGET:
        data, n = pack({}, 70, 0)
    open(OUT, "wb").write(data)
    print(f"mapa: {OUT} con {n} teselas ({len(data)} bytes)")


if __name__ == "__main__":
    main()
