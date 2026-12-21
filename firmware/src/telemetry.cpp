#include "telemetry.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ardupilotmega/mavlink.h>

Telem T;

static WiFiUDP udp;
static bool udpOpen = false;
IPAddress backpackIp;   // IP del Backpack encontrada por mDNS (la rellena la tarea de meteo)
static IPAddress lastSender;
static uint16_t lastSenderPort = 14550;
static uint32_t tHbOut = 0, tRate = 0, msgsInSecond = 0;

// Identidad de la pantalla en MAVLink: solo escucha. Nunca pide frecuencias de mensajes.
static const uint8_t MY_SYSID = 252;
static const uint8_t MY_COMPID = 190;

static const char *planeMode(uint32_t m) {
  switch (m) {
    case 0: return "MANUAL"; case 1: return "CIRCLE"; case 2: return "STABILIZE"; case 3: return "TRAINING";
    case 4: return "ACRO"; case 5: return "FBWA"; case 6: return "FBWB"; case 7: return "CRUISE";
    case 8: return "AUTOTUNE"; case 10: return "AUTO"; case 11: return "RTL"; case 12: return "LOITER";
    case 13: return "TAKEOFF"; case 14: return "AVOID"; case 15: return "GUIDED"; case 17: return "QSTABILIZE";
    case 18: return "QHOVER"; case 19: return "QLOITER"; case 20: return "QLAND"; case 21: return "QRTL";
    case 22: return "QAUTOTUNE"; case 23: return "QACRO"; case 24: return "THERMAL"; case 25: return "LOITER-QLAND";
    default: return "MODO ?";
  }
}

static const char *copterMode(uint32_t m) {
  switch (m) {
    case 0: return "STABILIZE"; case 1: return "ACRO"; case 2: return "ALT HOLD"; case 3: return "AUTO";
    case 4: return "GUIDED"; case 5: return "LOITER"; case 6: return "RTL"; case 7: return "CIRCLE";
    case 9: return "LAND"; case 11: return "DRIFT"; case 13: return "SPORT"; case 14: return "FLIP";
    case 15: return "AUTOTUNE"; case 16: return "POSHOLD"; case 17: return "BRAKE"; case 18: return "THROW";
    case 20: return "GUIDED NOGPS"; case 21: return "SMART RTL"; case 22: return "FLOWHOLD"; case 23: return "FOLLOW";
    case 24: return "ZIGZAG"; case 27: return "AUTO RTL";
    default: return "MODO ?";
  }
}

static VehicleKind kindFromType(uint8_t t) {
  switch (t) {
    case MAV_TYPE_QUADROTOR: case MAV_TYPE_HEXAROTOR: case MAV_TYPE_OCTOROTOR:
    case MAV_TYPE_TRICOPTER: case MAV_TYPE_COAXIAL: case MAV_TYPE_DODECAROTOR:
      return VK_QUAD;
    case MAV_TYPE_FIXED_WING:
    case MAV_TYPE_VTOL_TAILSITTER_DUOROTOR: case MAV_TYPE_VTOL_TAILSITTER_QUADROTOR:
    case MAV_TYPE_VTOL_TILTROTOR: case MAV_TYPE_VTOL_FIXEDROTOR: case MAV_TYPE_VTOL_TAILSITTER:
    case MAV_TYPE_VTOL_TILTWING:
      return VK_VTOL;
    default:
      return VK_UNKNOWN;
  }
}

static void updateHome() {
  if (!T.hasHome || !T.tPos) return;
  const double k = 0.0000001 * DEG_TO_RAD;
  double lat1 = T.lat * k, lat2 = T.homeLat * k;
  double dLat = (T.homeLat - T.lat) * k;
  double dLon = (T.homeLon - T.lon) * k * cos((lat1 + lat2) / 2);
  T.homeDist = sqrt(dLat * dLat + dLon * dLon) * 6371000.0;
  float b = atan2(dLon, dLat) * RAD_TO_DEG;
  if (b < 0) b += 360;
  T.homeBearing = b;
}

static void handle(const mavlink_message_t &msg) {
  // Solo el autopiloto (componente 1) del primer avión que se oiga
  if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
    mavlink_heartbeat_t hb;
    mavlink_msg_heartbeat_decode(&msg, &hb);
    if (hb.autopilot == MAV_AUTOPILOT_INVALID || hb.type == MAV_TYPE_GCS) return;
    if (msg.compid != MAV_COMP_ID_AUTOPILOT1) return;
    if (T.sysid == 0) T.sysid = msg.sysid;
    if (msg.sysid != T.sysid) return;
    T.tHeartbeat = millis();
    T.mavType = hb.type;
    T.detected = kindFromType(hb.type);
    T.isCopterFw = (T.detected == VK_QUAD);
    T.customMode = hb.custom_mode;
    T.armed = hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED;
    const char *m = T.isCopterFw ? copterMode(hb.custom_mode) : planeMode(hb.custom_mode);
    strncpy(T.mode, m, sizeof(T.mode) - 1);
    T.vtolMode = !T.isCopterFw && ((hb.custom_mode >= 17 && hb.custom_mode <= 23) || hb.custom_mode == 25);
    return;
  }
  if (T.sysid && msg.sysid != T.sysid) return;

  switch (msg.msgid) {
    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t a; mavlink_msg_attitude_decode(&msg, &a);
      T.roll = a.roll * RAD_TO_DEG; T.pitch = a.pitch * RAD_TO_DEG; T.yaw = a.yaw * RAD_TO_DEG;
      T.tAttitude = millis();
    } break;
    case MAVLINK_MSG_ID_VFR_HUD: {
      mavlink_vfr_hud_t h; mavlink_msg_vfr_hud_decode(&msg, &h);
      T.airspeed = h.airspeed; T.groundspeed = h.groundspeed; T.climb = h.climb;
      T.heading = h.heading; T.throttle = h.throttle;
      T.tHud = millis();
    } break;
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
      mavlink_global_position_int_t p; mavlink_msg_global_position_int_decode(&msg, &p);
      T.lat = p.lat; T.lon = p.lon; T.altRel = p.relative_alt / 1000.0f;
      T.tPos = millis();
      updateHome();
    } break;
    case MAVLINK_MSG_ID_HOME_POSITION: {
      mavlink_home_position_t h; mavlink_msg_home_position_decode(&msg, &h);
      T.homeLat = h.latitude; T.homeLon = h.longitude; T.hasHome = true;
      updateHome();
    } break;
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
      mavlink_gps_raw_int_t g; mavlink_msg_gps_raw_int_decode(&msg, &g);
      T.fixType = g.fix_type; T.sats = g.satellites_visible;
      T.hdop = (g.eph == UINT16_MAX) ? 99 : g.eph / 100.0f;
      if (g.cog != UINT16_MAX) T.cog = g.cog / 100.0f;
      T.tGps = millis();
    } break;
    case MAVLINK_MSG_ID_SYS_STATUS: {
      mavlink_sys_status_t s; mavlink_msg_sys_status_decode(&msg, &s);
      T.voltage = s.voltage_battery / 1000.0f;
      T.current = s.current_battery < 0 ? 0 : s.current_battery / 100.0f;
      T.batteryPct = s.battery_remaining;
      T.sensorsPresent = s.onboard_control_sensors_present;
      T.sensorsHealth = s.onboard_control_sensors_health;
      T.tSys = millis();
    } break;
    case MAVLINK_MSG_ID_BATTERY_STATUS: {
      mavlink_battery_status_t b; mavlink_msg_battery_status_decode(&msg, &b);
      if (b.id == 0) T.mahUsed = b.current_consumed;
    } break;
    case MAVLINK_MSG_ID_POWER_STATUS: {
      mavlink_power_status_t p; mavlink_msg_power_status_decode(&msg, &p);
      T.vcc = p.Vcc / 1000.0f; T.vservo = p.Vservo / 1000.0f;
    } break;
    case MAVLINK_MSG_ID_RADIO_STATUS: {
      mavlink_radio_status_t r; mavlink_msg_radio_status_decode(&msg, &r);
      T.rssi = r.rssi; T.remrssi = r.remrssi; T.noise = r.noise; T.rxErrors = r.rxerrors;
      T.tRadio = millis();
    } break;
    case MAVLINK_MSG_ID_VIBRATION: {
      mavlink_vibration_t v; mavlink_msg_vibration_decode(&msg, &v);
      T.vibe[0] = v.vibration_x; T.vibe[1] = v.vibration_y; T.vibe[2] = v.vibration_z;
      T.tVibe = millis();
    } break;
    case MAVLINK_MSG_ID_WIND: {
      mavlink_wind_t w; mavlink_msg_wind_decode(&msg, &w);
      T.windDir = w.direction < 0 ? w.direction + 360 : w.direction;
      T.windSpeed = w.speed;
      T.tWind = millis();
    } break;
    case MAVLINK_MSG_ID_EKF_STATUS_REPORT: {
      mavlink_ekf_status_report_t e; mavlink_msg_ekf_status_report_decode(&msg, &e);
      T.ekfVel = e.velocity_variance; T.ekfPosH = e.pos_horiz_variance;
      T.ekfPosV = e.pos_vert_variance; T.ekfCompass = e.compass_variance;
      T.tEkf = millis();
    } break;
    case MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4: {
      mavlink_esc_telemetry_1_to_4_t e; mavlink_msg_esc_telemetry_1_to_4_decode(&msg, &e);
      for (int i = 0; i < 4; i++) {
        T.escRpm[i] = e.rpm[i]; T.escTemp[i] = e.temperature[i]; T.escCurrent[i] = e.current[i] / 100.0f;
      }
      T.tEsc = millis();
    } break;
    case MAVLINK_MSG_ID_STATUSTEXT: {
      mavlink_statustext_t s; mavlink_msg_statustext_decode(&msg, &s);
      memcpy(T.text, s.text, 50); T.text[50] = 0;
      T.textSeverity = s.severity;
      T.tText = millis();
    } break;
    default: break;
  }
}


// ------------------------------------------------------------------ CRSF (Betaflight, Link Mode Normal)
// El Backpack reenvía por WiFi las tramas CRSF de telemetría: [dirección][longitud][tipo][datos][CRC8].
static uint8_t crc8_dvb_s2(const uint8_t *d, uint8_t n) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : (crc << 1);
  }
  return crc;
}
static int32_t be32(const uint8_t *p) { return (int32_t)((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]); }
static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }

static void crsfFrame(uint8_t type, const uint8_t *p, uint8_t n) {
  uint32_t now = millis();
  T.protocol = PR_CRSF;
  T.tLastRx = now;
  T.msgsTotal++;
  msgsInSecond++;
  switch (type) {
    case 0x14: T.crsfCount[0]++; break;
    case 0x08: T.crsfCount[1]++; break;
    case 0x1E: T.crsfCount[2]++; break;
    case 0x21: T.crsfCount[3]++; break;
    case 0x02: T.crsfCount[4]++; break;
    case 0x07: case 0x09: T.crsfCount[5]++; break;
    default: break;
  }
  switch (type) {
    case 0x02:   // GPS
      if (n >= 15) {
        T.lat = be32(p); T.lon = be32(p + 4);
        T.groundspeed = be16(p + 8) / 36.0f;          // km/h x10 -> m/s
        T.cog = be16(p + 10) / 100.0f;
        T.sats = p[14];
        T.fixType = (T.sats >= 5 && T.lat != 0) ? 3 : (T.sats > 0 ? 1 : 0);
        T.hdop = T.fixType >= 3 ? 1.0f : 99;
        T.tGps = T.tPos = now;
        // Betaflight no envía la casa: tomamos la primera posición buena al armar
        if (T.armed && !T.hasHome && T.fixType >= 3) { T.homeLat = T.lat; T.homeLon = T.lon; T.hasHome = true; }
        updateHome();
      }
      break;
    case 0x07:   // variómetro
      if (n >= 2) { T.climb = (int16_t)be16(p) / 100.0f; T.tHud = now; }
      break;
    case 0x08:   // batería
      if (n >= 8) {
        T.voltage = be16(p) / 10.0f;
        T.current = be16(p + 2) / 10.0f;
        T.mahUsed = (int32_t)((uint32_t)p[4] << 16 | (uint32_t)p[5] << 8 | p[6]);
        T.batteryPct = p[7];
        T.tSys = now;
      }
      break;
    case 0x09:   // altura barométrica
      if (n >= 2) {
        uint16_t v = be16(p);
        T.altRel = (v & 0x8000) ? (v & 0x7FFF) : (v - 10000) / 10.0f;
        T.tPos = now;
      }
      break;
    case 0x14:   // estadísticas del enlace
      if (n >= 10) {
        T.rssiDbm = (p[0] & 0x80) ? (int8_t)p[0] : -(int16_t)p[0];   // ELRS lo manda con signo; otros, como -dBm
        T.lqUp = p[2];
        T.snrUp = (int8_t)p[3];
        T.lqDown = p[8];
        T.rssi = (uint8_t)min(254, p[2] * 254 / 100);
        T.remrssi = (uint8_t)min(254, p[8] * 254 / 100);
        T.tRadio = now;
      }
      break;
    case 0x1E:   // actitud (radianes x10000)
      if (n >= 6) {
        T.pitch = (int16_t)be16(p) / 10000.0f * RAD_TO_DEG;
        T.roll = (int16_t)be16(p + 2) / 10000.0f * RAD_TO_DEG;
        T.yaw = (int16_t)be16(p + 4) / 10000.0f * RAD_TO_DEG;
        if (!fresh(T.tGps) || T.groundspeed < 1) { float h = T.yaw; if (h < 0) h += 360; T.heading = (int16_t)h; }
        T.tAttitude = T.tHud = now;
      }
      break;
    case 0x21: { // modo de vuelo (texto); Betaflight añade '*' si está desarmado
      char m[16]; uint8_t k = 0;
      for (uint8_t i = 0; i < n && p[i] && k < sizeof(m) - 1; i++) m[k++] = p[i];
      m[k] = 0;
      // Betaflight marca el desarmado con un símbolo al final: '*' (desarmado) o '!' (armado bloqueado).
      // "!FS!" es el failsafe: empieza por '!' y no es desarmado.
      bool disarmed = k && (m[k - 1] == '*' || (m[k - 1] == '!' && strcmp(m, "!FS!") != 0));
      if (disarmed) m[--k] = 0;
      T.armed = !disarmed;
      // Nombres de Betaflight -> nombres de los modos tal como salen en el configurador
      static const char *const names[][3] = {
        {"AIR", "ACRO", "airmode activado"}, {"ACRO", "ACRO", "sin airmode"},
        {"STAB", "ANGLE", "autonivelado"},   {"ANGL", "ANGLE", "autonivelado"},
        {"HOR", "HORIZON", "autonivelado"},  {"RTH", "GPS RESCUE", "volviendo a casa"},
        {"MANU", "PASSTHRU", "sin estabilizar"}, {"!FS!", "FAILSAFE", "sin señal de radio"},
        {"ALTH", "ALT HOLD", "mantiene altura"}, {"POSH", "POS HOLD", "mantiene posición"},
        {"WAIT", "ESPERA GPS", "rescate esperando fix"}, {"!ERR", "ERROR", "revisa Betaflight"},
      };
      const char *shown = m, *sub = "";
      for (auto &e : names) if (!strcmp(m, e[0])) { shown = e[1]; sub = e[2]; break; }
      strncpy(T.mode, shown, sizeof(T.mode) - 1);
      T.mode[sizeof(T.mode) - 1] = 0;
      strncpy(T.modeSub, sub, sizeof(T.modeSub) - 1);
      T.modeSub[sizeof(T.modeSub) - 1] = 0;
      T.detected = VK_QUAD;   // CRSF = dron con Betaflight
      T.isCopterFw = true;
      T.vtolMode = false;
      T.tHeartbeat = now;
    } break;
    default: break;
  }
}

static uint8_t cbuf[64];
static uint8_t cpos = 0;
static void crsfByte(uint8_t b) {
  if (cpos == 0) {
    if (b == 0xC8 || b == 0xEA || b == 0xEE || b == 0xEC) cbuf[cpos++] = b;
    return;
  }
  if (cpos == 1) {
    if (b < 2 || b > 62) { cpos = 0; return; }
    cbuf[cpos++] = b;
    return;
  }
  cbuf[cpos++] = b;
  uint8_t len = cbuf[1];
  if (cpos == len + 2) {
    if (crc8_dvb_s2(cbuf + 2, len - 1) == cbuf[len + 1]) crsfFrame(cbuf[2], cbuf + 3, len - 2);
    cpos = 0;
  }
}

void telemetryBegin() {
  // Se llama cada vez que la pantalla (re)conecta al WiFi: tras un salto a la zona WiFi del
  // móvil hay que reabrir el puerto para no quedarse con un socket muerto.
  if (udpOpen) udp.stop();
  lastSender = IPAddress();
  udpOpen = udp.begin(14550);
  Serial.printf("[mavlink] escuchando UDP 14550: %s\n", udpOpen ? "sí" : "error");
}

static void sendTo(const IPAddress &ip, uint16_t port, const uint8_t *buf, uint16_t len) {
  udp.beginPacket(ip, port);
  udp.write(buf, len);
  udp.endPacket();
}

static void sendHeartbeat() {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  mavlink_msg_heartbeat_pack(MY_SYSID, MY_COMPID, &msg, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  if (lastSender) {
    // Ya sabemos quién manda la telemetría: le respondemos a él (el Backpack escucha en 14555).
    sendTo(lastSender, lastSenderPort, buf, len);
    return;
  }
  // Aún no llega nada. En su propia red el Backpack manda a todos, pero conectado a otra red
  // (p. ej. la zona WiFi del móvil) solo envía al equipo que le haya escrito antes a su 14555
  // ("GCS IP UNSET" en su web). Nos presentamos por todas las vías posibles:
  // 1) a la IP del Backpack encontrada por mDNS (elrs_txbp.local)
  if (backpackIp) sendTo(backpackIp, 14555, buf, len);
  // 2) a la puerta de enlace (cuando la red es la del propio Backpack, es él)
  IPAddress gw = WiFi.gatewayIP();
  if (gw) sendTo(gw, 14555, buf, len);
  // 3) a cada equipo de la red si es pequeña (la zona WiFi del iPhone es una /28: 14 equipos),
  //    porque muchos móviles no reenvían los mensajes a todos (broadcast)
  IPAddress me = WiFi.localIP(), mask = WiFi.subnetMask();
  uint32_t m = ((uint32_t)mask[0] << 24) | ((uint32_t)mask[1] << 16) | ((uint32_t)mask[2] << 8) | mask[3];
  uint32_t ip = ((uint32_t)me[0] << 24) | ((uint32_t)me[1] << 16) | ((uint32_t)me[2] << 8) | me[3];
  uint32_t hosts = ~m;
  if (m && hosts <= 64) {
    for (uint32_t h = 1; h < hosts; h++) {
      uint32_t a = (ip & m) | h;
      if (a == ip) continue;
      sendTo(IPAddress(a >> 24, (a >> 16) & 255, (a >> 8) & 255, a & 255), 14555, buf, len);
    }
  }
  // 4) y a toda la red (broadcast)
  IPAddress bc = WiFi.broadcastIP();
  sendTo(bc ? bc : IPAddress(255, 255, 255, 255), 14555, buf, len);
}

void telemetryLoop() {
  static uint32_t tRetry = 0;
  if (!udpOpen) {
    // Si el puerto no se pudo abrir (p. ej. justo tras reconectar), reintentar cada 2 s
    if (WiFi.status() == WL_CONNECTED && millis() - tRetry > 2000) {
      tRetry = millis();
      udpOpen = udp.begin(14550);
      Serial.printf("[mavlink] reintento UDP 14550: %s\n", udpOpen ? "sí" : "error");
    }
    if (!udpOpen) return;
  }
  static uint8_t buf[1500];
  static mavlink_message_t msg;
  static mavlink_status_t status;

  int size;
  while ((size = udp.parsePacket()) > 0) {
    lastSender = udp.remoteIP();
    lastSenderPort = udp.remotePort();
    int n = udp.read(buf, sizeof(buf));
    T.udpPackets++;
    if (n > 0) T.udpBytes += n;
    T.tUdp = millis();
    for (int i = 0; i < n; i++) {
      crsfByte(buf[i]);
      if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
        T.protocol = PR_MAVLINK;
        T.msgsTotal++;
        msgsInSecond++;
        T.tLastRx = millis();
        handle(msg);
      }
    }
  }
  strncpy(T.sourceIp, lastSender ? lastSender.toString().c_str() : "", sizeof(T.sourceIp) - 1);

  uint32_t now = millis();
  if (now - tRate >= 1000) {
    tRate = now;
    T.msgsPerSec = msgsInSecond;
    T.rateHistory[T.rateIdx] = msgsInSecond;
    T.rateIdx = (T.rateIdx + 1) % 60;
    msgsInSecond = 0;
  }
  // Latido para que el Backpack sepa que la pantalla escucha: cada 2 s mientras no llegue nada;
  // con telemetría llegando, cada 2 s en MAVLink y cada 10 s en CRSF (solo para no caducar).
  const bool receiving = fresh(T.tUdp, 3000);
  const uint32_t hbEvery = !receiving ? 2000 : (T.protocol == PR_CRSF ? 10000 : 2000);
  if (now - tHbOut >= hbEvery) {
    tHbOut = now;
    if (!receiving) lastSender = IPAddress();   // si se cortó, volver a buscar al Backpack
    sendHeartbeat();
  }
}

bool telemetryPortOpen() { return udpOpen; }

bool linkAlive() { return fresh(T.tLastRx, 3000); }
