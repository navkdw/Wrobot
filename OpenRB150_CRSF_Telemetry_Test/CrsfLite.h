/*************************************************************************************************
 * CrsfLite - 경량 CRSF(Crossfire / ExpressLRS) 수신 + 텔레메트리 송신
 *
 * OpenRB-150(SAMD21) 에서 CRSFforArduino 라이브러리 없이 동작하도록 만든 최소 구현입니다.
 *  - 수신 : RC_CHANNELS_PACKED(0x16, 16채널 x 11bit), LINK_STATISTICS(0x14)
 *  - 송신 : GPS(0x02) 텔레메트리 (RC 프레임 수신 직후 1프레임 송신)
 *
 * CRSF 프레임 형식
 *   [주소 1B][길이 1B][타입 1B][페이로드 N B][CRC8 1B]
 *   길이 = 타입 + 페이로드 + CRC  (= N + 2), CRC8(다항식 0xD5)는 타입~페이로드 범위
 *************************************************************************************************/
#pragma once

#include <Arduino.h>

class CrsfLite {
public:
  static const uint8_t  CH_COUNT       = 16;
  static const uint32_t DEFAULT_BAUD   = 420000;

  // 수신기가 보내는 LINK_STATISTICS(0x14) 내용
  struct LinkStats {
    uint8_t uplinkRssi1;     // -dBm (예: 60 → -60dBm)
    uint8_t uplinkRssi2;     // -dBm
    uint8_t uplinkLq;        // 0~100 %
    int8_t  uplinkSnr;       // dB
    uint8_t activeAntenna;
    uint8_t rfMode;
    uint8_t uplinkTxPower;   // 송신기 출력 인덱스
    uint8_t downlinkRssi;    // -dBm
    uint8_t downlinkLq;      // 0~100 %
    int8_t  downlinkSnr;     // dB
  };

  explicit CrsfLite(HardwareSerial &port) : _port(port) {}

  void begin(uint32_t baud = DEFAULT_BAUD);

  // loop() 에서 가능한 자주 호출. 새 RC 채널 프레임을 받았으면 true.
  bool update();

  // 채널 번호는 1~16
  uint16_t channelRaw(uint8_t ch) const;   // 172(988us) ~ 992(1500us) ~ 1811(2012us)
  uint16_t channelUs(uint8_t ch) const;    // 마이크로초 환산값

  // 마지막 RC 프레임 이후 timeoutMs 이내이고, 링크 통계상 LQ 가 0 이 아니면 true
  bool linkUp(uint32_t timeoutMs) const;

  bool             hasLinkStats() const { return _hasLinkStats; }
  const LinkStats &linkStats()    const { return _link; }

  // GPS 텔레메트리를 예약. 다음 RC 프레임 수신 직후 송신된다.
  //   lat1e7/lon1e7 : 도 x 1e7 (RTK 정밀도 유지를 위해 정수로 받음)
  //   speedKmh10    : km/h x 10
  //   headingCdeg   : 도 x 100 (0~35999)
  //   altM          : 해발고도 [m] (-1000 ~ 64535)
  void setGps(int32_t lat1e7, int32_t lon1e7, uint16_t speedKmh10,
              uint16_t headingCdeg, int32_t altM, uint8_t sats);

  // 통계
  uint32_t rcFrames()   const { return _rcFrames; }
  uint32_t crcErrors()  const { return _crcErrors; }
  uint32_t telemSent()  const { return _telemSent; }
  uint32_t lastRcMs()   const { return _lastRcMs; }

private:
  static const uint8_t MAX_FRAME = 64;   // 주소+길이 포함 최대 프레임 길이

  static uint8_t crc8(const uint8_t *data, uint8_t len);
  static bool    isSyncByte(uint8_t b);
  void handleFrame();
  void sendPendingTelemetry();

  HardwareSerial &_port;

  uint8_t  _rx[MAX_FRAME];
  uint8_t  _rxPos = 0;

  uint16_t  _ch[CH_COUNT];
  LinkStats _link = {};
  bool      _hasLinkStats = false;

  uint8_t  _gpsPayload[15];
  bool     _gpsPending = false;

  uint32_t _lastRcMs  = 0;
  uint32_t _rcFrames  = 0;
  uint32_t _crcErrors = 0;
  uint32_t _telemSent = 0;
};
