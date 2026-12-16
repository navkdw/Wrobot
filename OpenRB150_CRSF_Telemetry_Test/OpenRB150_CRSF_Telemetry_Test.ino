/*************************************************************************************************
 * 벽면로버 CRSF 수신 + GPS 텔레메트리 테스트 스케치 (OpenRB-150)
 *
 * 송수신기를 PPM(Radiolink R8FM) 에서 텔레메트리가 되는 CRSF(ExpressLRS / TBS Crossfire) 로
 * 바꾸기 위한 1차 시험용 스케치입니다. 모터/ESC 는 구동하지 않습니다.
 *
 *  - CRSF 수신기   : Serial3 (Pin 14 = TX → 수신기 RX, Pin 13 = RX ← 수신기 TX), 420000bps
 *  - 조종 신호     : 16채널 수신, CH1~CH8 을 µs(988~2012) 로 시리얼 모니터에 출력
 *  - 링크 상태     : LINK_STATISTICS 의 RSSI / LQ / SNR 출력, 100ms 무신호 또는 LQ=0 이면 link=0
 *  - GPS 역전송    : GPS(0x02) 텔레메트리 프레임을 5Hz 로 송신 → 조종기(EdgeTX 등) 센서 화면에 GPS 표시
 *  - GPS 소스      : GPS_SOURCE 1 = Serial2 로 들어오는 NMEA(GGA/RMC), 0 = 더미(원 궤적) 데이터
 *  - CRSF 구현     : CRSF_USE_LIBRARY 0 = 내장 CrsfLite(기본), 1 = CRSFforArduino 라이브러리
 *                    (라이브러리는 OpenRB-150 을 미지원 보드로 판정해 begin() 이 실패하므로
 *                     README 의 패치 후 사용. 자세한 내용은 README 참고)
 *  - 시리얼 모니터 : USB, 115200bps, 200ms 주기 출력
 *************************************************************************************************/

#include <Arduino.h>
#include "NmeaGps.h"   // 함수 원형 자동 생성 전에 GpsData 가 보이도록 맨 위에 둔다

// ===============================================================================================
// 1. 설정
// ===============================================================================================
#ifndef CRSF_USE_LIBRARY
#define CRSF_USE_LIBRARY   0            // 0: 내장 CrsfLite, 1: CRSFforArduino 라이브러리
#endif
#define CRSF_SERIAL        Serial3      // OpenRB-150 Pin 13(RX) / Pin 14(TX), SERCOM5
#define CRSF_BAUD          420000       // ELRS/Crossfire 기본. 수신기 설정이 다르면 맞춰 변경

#ifndef GPS_SOURCE
#define GPS_SOURCE         0            // 0: 더미 데이터, 1: NMEA GPS 모듈
#endif
#define GPS_SERIAL         Serial2      // OpenRB-150 4핀 UART 커넥터 (SERCOM4)
#define GPS_BAUD           9600         // u-blox M8N 기본 9600, F9P 는 보통 38400/115200

#define LINK_TIMEOUT_MS    100          // 이 시간 동안 RC 프레임이 없으면 링크 끊김
#define TELEM_PERIOD_MS    200          // GPS 텔레메트리 갱신 주기 (5Hz)
#define PRINT_PERIOD_MS    200          // 시리얼 모니터 출력 주기
#define GPS_STALE_MS       2000         // NMEA 모드: 이 시간 동안 유효 GGA 가 없으면 위성 0 으로 송신

// 더미 GPS: 기준점 주위 반경 10m 원을 60초에 한 바퀴 (값이 변하는지 조종기에서 확인용)
#define DUMMY_LAT_DEG      37.5665
#define DUMMY_LON_DEG      126.9780
#define DUMMY_ALT_M        50
#define DUMMY_RADIUS_M     10.0
#define DUMMY_PERIOD_S     60.0

// ===============================================================================================
// 2. CRSF 래퍼 (내장 구현 / 라이브러리 공통 인터페이스)
// ===============================================================================================
#if CRSF_USE_LIBRARY
#include <CRSFforArduino.hpp>

CRSFforArduino crsfLib(&CRSF_SERIAL);

static uint16_t      libChRaw[crsfProtocol::RC_CHANNEL_COUNT];
static bool          libFailsafe   = true;
static uint32_t      libLastRcMs   = 0;
static uint32_t      libRcFrames   = 0;
static bool          libHasLink    = false;
static serialReceiverLayer::link_statistics_t libLink;

static void onLibRc(serialReceiverLayer::rcChannels_t *rc) {
  memcpy(libChRaw, rc->value, sizeof(libChRaw));
  libFailsafe = rc->failsafe;
  libLastRcMs = millis();
  libRcFrames++;
}
static void onLibLink(serialReceiverLayer::link_statistics_t ls) {
  libLink = ls;
  libHasLink = true;
}

static bool crsfBegin() {
  for (auto &v : libChRaw) v = 992;
  if (!crsfLib.begin(CRSF_BAUD)) return false;
  crsfLib.setRcChannelsCallback(onLibRc);
  crsfLib.setLinkStatisticsCallback(onLibLink);
  return true;
}
static void crsfUpdate() { crsfLib.update(); }
static uint16_t crsfChUs(uint8_t ch) { return (ch >= 1 && ch <= 16) ? crsfLib.rcToUs(libChRaw[ch - 1]) : 1500; }
static bool crsfLinkUp() { return libRcFrames > 0 && !libFailsafe && (millis() - libLastRcMs) <= LINK_TIMEOUT_MS; }
static uint32_t crsfRcFrames() { return libRcFrames; }
static void printLinkStats() {
  if (!libHasLink) { Serial.print(F("RSSI -- LQ --")); return; }
  Serial.print(F("RSSI -")); Serial.print(libLink.rssi);
  Serial.print(F(" LQ "));   Serial.print(libLink.lqi);
  Serial.print(F(" SNR "));  Serial.print(libLink.snr);
}
static void crsfSetGps(int32_t lat1e7, int32_t lon1e7, uint16_t speedKmh10,
                       uint16_t headingCdeg, int32_t altCm, uint8_t sats) {
  // 라이브러리 단위: 위경도[도, float], 고도[cm], 속도[cm/s], 방향[도]
  // 주의: float 위경도는 약 7자리 정밀도라 경도 126.x 에서 ~1m 오차가 생긴다 (RTK 단계에서는 내장 구현 권장).
  float speedCms = speedKmh10 * (100000.0f / 36000.0f);   // (km/h x10) → cm/s
  crsfLib.telemetryWriteGPS(lat1e7 / 1e7f, lon1e7 / 1e7f, (float)altCm, speedCms,
                            headingCdeg / 100.0f, sats);
}
static uint32_t crsfTelemSent() { return 0; }   // 라이브러리는 송신 횟수를 제공하지 않음
static uint32_t crsfCrcErrors() { return 0; }

#else
#include "CrsfLite.h"

CrsfLite crsf(CRSF_SERIAL);

static bool crsfBegin() { crsf.begin(CRSF_BAUD); return true; }
static void crsfUpdate() { crsf.update(); }
static uint16_t crsfChUs(uint8_t ch) { return crsf.channelUs(ch); }
static bool crsfLinkUp() { return crsf.linkUp(LINK_TIMEOUT_MS); }
static uint32_t crsfRcFrames() { return crsf.rcFrames(); }
static void printLinkStats() {
  if (!crsf.hasLinkStats()) { Serial.print(F("RSSI -- LQ --")); return; }
  const CrsfLite::LinkStats &ls = crsf.linkStats();
  Serial.print(F("RSSI -")); Serial.print(ls.uplinkRssi1);
  Serial.print(F(" LQ "));   Serial.print(ls.uplinkLq);
  Serial.print(F(" SNR "));  Serial.print(ls.uplinkSnr);
}
static void crsfSetGps(int32_t lat1e7, int32_t lon1e7, uint16_t speedKmh10,
                       uint16_t headingCdeg, int32_t altCm, uint8_t sats) {
  // 고도는 m 단위로 반올림
  int32_t altM = (altCm >= 0) ? (altCm + 50) / 100 : (altCm - 50) / 100;
  crsf.setGps(lat1e7, lon1e7, speedKmh10, headingCdeg, altM, sats);
}
static uint32_t crsfTelemSent() { return crsf.telemSent(); }
static uint32_t crsfCrcErrors() { return crsf.crcErrors(); }
#endif

// ===============================================================================================
// 3. GPS 소스
// ===============================================================================================
NmeaGps gps;

#if GPS_SOURCE == 0
static void updateDummyGps(GpsData &d) {
  const float t     = millis() / 1000.0f;
  const float theta = 2.0f * (float)PI * t / (float)DUMMY_PERIOD_S;     // 북쪽 기준 시계방향 각
  const float north = (float)DUMMY_RADIUS_M * cosf(theta);
  const float east  = (float)DUMMY_RADIUS_M * sinf(theta);
  const float mPerDegLat = 111320.0f;
  const float mPerDegLon = 111320.0f * cosf((float)DUMMY_LAT_DEG * (float)DEG_TO_RAD);

  // 기준점은 정수로 두고 작은 오프셋만 float 로 계산 → 1e-7 도 단위 정밀도 유지
  d.lat1e7 = (int32_t)(DUMMY_LAT_DEG * 1e7) + (int32_t)(north / mPerDegLat * 1e7f);
  d.lon1e7 = (int32_t)(DUMMY_LON_DEG * 1e7) + (int32_t)(east  / mPerDegLon * 1e7f);
  d.altCm  = DUMMY_ALT_M * 100L;

  const float speedMs = 2.0f * (float)PI * (float)DUMMY_RADIUS_M / (float)DUMMY_PERIOD_S;
  d.speedKmh10  = (uint16_t)(speedMs * 36.0f + 0.5f);                   // m/s → km/h x10
  float heading = fmodf(theta * (float)RAD_TO_DEG + 90.0f, 360.0f);     // 원의 접선 방향
  d.headingCdeg = (uint16_t)(heading * 100.0f);
  d.sats        = 12;
  d.fixQuality  = 4;                                                    // RTK Fixed 흉내
  d.hdop100     = 80;
  d.hasPosition = true;
  d.lastFixMs   = millis();
}
#endif

static void pollGps() {
#if GPS_SOURCE == 1
  while (GPS_SERIAL.available() > 0) gps.encode((char)GPS_SERIAL.read());
#else
  updateDummyGps(gps.data());
#endif
}

static void queueGpsTelemetry() {
  const GpsData &d = gps.data();
  const bool fresh = d.hasPosition && (millis() - d.lastFixMs) <= GPS_STALE_MS && d.fixQuality > 0;
  // 위치가 없거나 오래되면 위성 수 0 으로 보내 조종기에서 "No fix" 로 보이게 한다.
  crsfSetGps(d.lat1e7, d.lon1e7, d.speedKmh10, d.headingCdeg, d.altCm, fresh ? d.sats : 0);
}

// ===============================================================================================
// 4. 출력
// ===============================================================================================
static void printCoord(int32_t v1e7) {
  if (v1e7 < 0) { Serial.print('-'); v1e7 = -v1e7; }
  Serial.print(v1e7 / 10000000L);
  Serial.print('.');
  char buf[8];
  snprintf(buf, sizeof(buf), "%07ld", (long)(v1e7 % 10000000L));
  Serial.print(buf);
}

static const char *fixName(uint8_t q) {
  switch (q) {
    case 0:  return "NONE";
    case 1:  return "GPS";
    case 2:  return "DGPS";
    case 4:  return "RTK-FIX";
    case 5:  return "RTK-FLT";
    default: return "OTHER";
  }
}

static void printStatus() {
  char buf[8];
  Serial.print(F("CH1-8"));
  for (uint8_t ch = 1; ch <= 8; ch++) {
    snprintf(buf, sizeof(buf), " %4u", crsfChUs(ch));
    Serial.print(buf);
  }
  Serial.print(F(" | link=")); Serial.print(crsfLinkUp() ? 1 : 0);
  Serial.print(' ');
  printLinkStats();
  Serial.print(F(" rc#=")); Serial.print(crsfRcFrames());
  Serial.print(F(" crcErr=")); Serial.print(crsfCrcErrors());

  const GpsData &d = gps.data();
  Serial.print(F(" | GPS ")); Serial.print(fixName(d.fixQuality));
  Serial.print(F(" sat=")); Serial.print(d.sats);
  Serial.print(' '); printCoord(d.lat1e7);
  Serial.print(','); printCoord(d.lon1e7);
  Serial.print(F(" alt=")); Serial.print(d.altCm / 100.0f, 1);
  Serial.print(F(" spd=")); Serial.print(d.speedKmh10 / 10.0f, 1);
  Serial.print(F(" hdg=")); Serial.print(d.headingCdeg / 100.0f, 1);
  Serial.print(F(" | tlm#=")); Serial.println(crsfTelemSent());
}

// ===============================================================================================
// 5. setup / loop
// ===============================================================================================
static uint32_t telemTimer = 0;
static uint32_t printTimer = 0;
static bool     lastLink   = false;

void setup() {
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) { }     // USB 연결을 최대 2초만 기다림

  Serial.println(F("\n=== OpenRB-150 CRSF + GPS Telemetry Test ==="));
#if CRSF_USE_LIBRARY
  Serial.println(F("CRSF: CRSFforArduino library"));
#else
  Serial.println(F("CRSF: built-in CrsfLite"));
#endif
  Serial.print(F("CRSF port: Serial3 (RX=13, TX=14) @ ")); Serial.println(CRSF_BAUD);

#if GPS_SOURCE == 1
  GPS_SERIAL.begin(GPS_BAUD);
  Serial.print(F("GPS: NMEA on Serial2 @ ")); Serial.println(GPS_BAUD);
#else
  Serial.println(F("GPS: DUMMY (circle around reference point)"));
#endif

  if (!crsfBegin()) {
    Serial.println(F("[ERROR] CRSF begin() 실패. CRSFforArduino 는 OpenRB-150 을 미지원 보드로 판정합니다."));
    Serial.println(F("        README 의 라이브러리 패치를 적용하거나 CRSF_USE_LIBRARY 를 0 으로 하세요."));
    while (true) { delay(1000); }
  }
}

void loop() {
  const uint32_t now = millis();

  crsfUpdate();          // 가능한 자주 호출 (RC 프레임 파싱 + 예약된 텔레메트리 송신)
  pollGps();

  if (now - telemTimer >= TELEM_PERIOD_MS) {
    telemTimer = now;
    queueGpsTelemetry();
  }

  const bool link = crsfLinkUp();
  if (link != lastLink) {
    lastLink = link;
    Serial.println(link ? F("[LINK] CRSF 링크 연결") : F("[LINK] CRSF 링크 끊김 (FAILSAFE)"));
  }

  if (now - printTimer >= PRINT_PERIOD_MS) {
    printTimer = now;
    printStatus();
  }
}
