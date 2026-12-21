#include "telemetry.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ardupilotmega/mavlink.h>

Telem T;

static WiFiUDP udp;
static bool udpOpen = false;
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

void telemetryBegin() {
  if (udpOpen) return;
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
  } else {
    // Aún no llega nada: avisamos al Backpack (puerta de enlace de la red) y a toda la red.
    IPAddress gw = WiFi.gatewayIP();
    if (gw) sendTo(gw, 14555, buf, len);
    IPAddress bc = WiFi.broadcastIP();
    sendTo(bc ? bc : IPAddress(255, 255, 255, 255), 14555, buf, len);
  }
}

void telemetryLoop() {
  if (!udpOpen) return;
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
      if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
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
  // Latido mínimo cada 2 s, para que el Backpack sepa que la pantalla está escuchando.
  if (now - tHbOut >= 2000) {
    tHbOut = now;
    sendHeartbeat();
  }
}

bool linkAlive() { return fresh(T.tLastRx, 3000); }
