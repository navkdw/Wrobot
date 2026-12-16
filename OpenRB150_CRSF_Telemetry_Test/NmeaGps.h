/*************************************************************************************************
 * NmeaGps - 최소 NMEA 파서 (GGA + RMC)
 *
 * u-blox M8N / F9P(RTK) 등 일반 GPS 모듈의 NMEA 출력을 읽습니다.
 * 토커 ID 는 구분하지 않습니다 ($GPGGA, $GNGGA, $GLGGA ... 모두 처리).
 * 위도/경도는 정밀도 손실 없이 도 x 1e7 정수로 보관합니다 (1e-7도 ≈ 1.1cm, RTK 용).
 *************************************************************************************************/
#pragma once

#include <Arduino.h>

struct GpsData {
  int32_t  lat1e7       = 0;     // 위도  [도 x 1e7], 북(+)
  int32_t  lon1e7       = 0;     // 경도  [도 x 1e7], 동(+)
  int32_t  altCm        = 0;     // 해발고도 [cm]   (GGA)
  uint16_t speedKmh10   = 0;     // 대지속도 [km/h x 10] (RMC)
  uint16_t headingCdeg  = 0;     // 진행방향 [도 x 100]   (RMC)
  uint8_t  sats         = 0;     // 사용 위성 수       (GGA)
  uint8_t  fixQuality   = 0;     // GGA 품질: 0 없음, 1 GPS, 2 DGPS, 4 RTK Fixed, 5 RTK Float
  uint16_t hdop100      = 0;     // HDOP x 100
  bool     hasPosition  = false; // 한 번이라도 유효한 위치를 받았는지
  uint32_t lastFixMs    = 0;     // 마지막 유효 GGA 수신 시각 [ms]
};

class NmeaGps {
public:
  // 수신한 1바이트를 넣는다. 유효한 GGA/RMC 문장이 완성되면 true.
  bool encode(char c);

  const GpsData &data() const { return _d; }
  GpsData       &data()       { return _d; }

  uint32_t sentences()      const { return _sentences; }
  uint32_t checksumErrors() const { return _checksumErrors; }

private:
  static const uint8_t LINE_MAX = 100;   // NMEA 최대 82자 + 여유

  bool parseLine();
  void parseGga();
  void parseRmc();

  // idx 번째 필드(0 = 문장 ID) 시작 포인터와 길이
  bool field(uint8_t idx, const char *&start, uint8_t &len) const;

  static bool    parseCoord(const char *s, uint8_t len, char hemi, int32_t &out1e7);
  static int32_t parseFixed(const char *s, uint8_t len, uint8_t decimals, bool &ok);
  static int8_t  hexVal(char c);

  char     _line[LINE_MAX];
  uint8_t  _len = 0;
  bool     _inSentence = false;

  GpsData  _d;
  uint32_t _sentences = 0;
  uint32_t _checksumErrors = 0;
};
