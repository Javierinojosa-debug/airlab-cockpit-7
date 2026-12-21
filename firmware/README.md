# AIRLAB Cockpit & Maintenance · pantalla Waveshare 7"

Firmware para la **Waveshare ESP32-S3-Touch-LCD-7** (800×480, táctil). Escucha la telemetría MAVLink
que el Backpack ELRS de la RadioMaster TX15 manda por WiFi (UDP 14550) y la pinta como una cabina:
PFD fijo a la izquierda y, a la derecha, las páginas ND, MAPA, ENG, ELEC, NAV, LINK, MANT y AJUST.
Sirve para el Stallion VTOL (3 motores) y para un dron de 4 motores: lo detecta por el latido
MAVLink y también se puede elegir a mano.

Versión 0.3.0 · Javier Ruiz-Calderón

## Cargarlo en la pantalla (VS Code + PlatformIO)

1. Descomprime la carpeta `airlab-cockpit-7` y ábrela en VS Code: **File › Open Folder**.
2. Espera a que PlatformIO termine de preparar el proyecto (la primera vez descarga las librerías:
   GFX Library for Arduino, WiFiManager y las cabeceras MAVLink).
3. Conecta la pantalla por USB-C al puerto marcado **USB**.
4. En la barra de abajo de PlatformIO pulsa **→ Upload**.
5. Si no sube: mantén **BOOT**, pulsa y suelta **RESET**, suelta **BOOT** y vuelve a darle a Upload.
6. Para ver qué hace: **Serial Monitor** (115200). Sale la IP, si escucha en el 14550 y los mensajes.

## Conectarla a la TX15

1. Sin hélices. Enciende la TX15 y después el avión.
2. TX15: **SYS › Tools › ExpressLRS**. Espera a la **C** (enlazado). Link Mode en **MAVLink**.
3. **Backpack › Telemetry › WiFi** (no uses «Enable Backpack WiFi», eso es para actualizar).
4. La primera vez, la pantalla crea la red **AIRLAB-Pantalla**. Únete con el móvil, elige
   **ExpressLRS TX Backpack XXXXXX** y pon la clave `expresslrs`. También vale el punto de acceso
   del móvil si el Backpack está en modo Home WiFi.
5. La pantalla se queda escuchando en UDP 14550. Desde ahí arranca sola.

- **Cambiar de red:** AJUST › Red WiFi › CAMBIAR.
- **Borrar las redes guardadas:** mantén el dedo en la pantalla al encenderla.
- **La pantalla solo escucha:** no pide frecuencias de mensajes. Manda un latido MAVLink cada 2 s
  (identificador 252) para que el Backpack sepa que está ahí.

## Teclas

- **PFD** (amarilla): fija o suelta el horizonte. Suelto, la página ocupa toda la pantalla.
- **ND · ENG · ELEC · NAV · LINK · MANT · AJUST**: cambian la pantalla de la derecha.
- **Nombre de la aeronave** (arriba): abre la selección de aeronave.

## Betaflight (CRSF)

Con un dron con Betaflight deja el **Link Mode en Normal** (nunca en MAVLink: Betaflight no recibe
los mandos por MAVLink). El Backpack reenvía la telemetría CRSF por WiFi al mismo puerto 14550 y la
pantalla la lee: modo, armado, actitud, batería, GPS, altura, variómetro y calidad del enlace.

## Qué mensajes MAVLink usa

HEARTBEAT, ATTITUDE, VFR_HUD, GLOBAL_POSITION_INT, HOME_POSITION, GPS_RAW_INT, SYS_STATUS,
BATTERY_STATUS, POWER_STATUS, RADIO_STATUS, VIBRATION, WIND, EKF_STATUS_REPORT,
ESC_TELEMETRY_1_TO_4 y STATUSTEXT. Si alguno no llega, su dato sale como «--» o «sin medida».
Las RPM por motor solo aparecen si la controladora manda ESC_TELEMETRY (ESC con telemetría).

## Pendiente (próximas versiones)

- Descarga de los logs .bin (caja negra).
- Web de instalación desde Chrome (como la del Dakar).
- Apariencia clara.

## Archivos

- `src/board.*` pantalla RGB, expansor CH422G (retroiluminación y resets) y táctil GT911.
- `src/telemetry.*` WiFi UDP 14550 y lectura de MAVLink.
- `src/ui.*` todas las pantallas.
- `src/main.cpp` arranque, WiFi (WiFiManager), cronómetro de vuelo y ajustes guardados.
- `src/fonts/` fuente B612 convertida (licencia SIL Open Font License).

## Mapa offline

La memoria de 8 MB se reparte con `partitions.csv`: 3 MB para el programa y casi 5 MB (partición
`map`, 0x310000) para el mapa. `scripts/build_map.py` descarga del IGN las teselas de la zona de
Osuna (ortofoto PNOA y mapa topográfico MTN, zoom 12 a 17), las recomprime en JPEG para que quepan
y genera `map.bin`. Netlify lo hace en cada despliegue y la web de instalación lo graba junto al
firmware. Mapas: CC BY 4.0 ign.es.
