#include "CrsfLite.h"

namespace {
  // 주소
  const uint8_t ADDR_FLIGHT_CONTROLLER = 0xC8;   // 수신기 ↔ FC 통신의 Sync 바이트
  const uint8_t ADDR_RADIO_TRANSMITTER = 0xEA;
  const uint8_t ADDR_CRSF_RECEIVER     = 0xEC;
  const uint8_t ADDR_CRSF_TRANSMITTER  = 0xEE;

  // 프레임 타입
  const uint8_t TYPE_GPS              = 0x02;
  const uint8_t TYPE_LINK_STATISTICS  = 0x14;
  const uint8_t TYPE_RC_CHANNELS      = 0x16;

  const uint8_t GPS_PAYLOAD_LEN       = 15;
  const uint8_t RC_PAYLOAD_LEN        = 22;
  const uint8_t LINK_PAYLOAD_LEN      = 10;

  const uint16_t CH_CENTER_RAW        = 992;
}

void CrsfLite::begin(uint32_t baud) {
  for (uint8_t i = 0; i < CH_COUNT; i++) _ch[i] = CH_CENTER_RAW;
  _rxPos = 0;
  _port.begin(baud);
}

bool CrsfLite::isSyncByte(uint8_t b) {
  return b == ADDR_FLIGHT_CONTROLLER || b == ADDR_CRSF_TRANSMITTER ||
         b == ADDR_RADIO_TRANSMITTER || b == ADDR_CRSF_RECEIVER;
}

uint8_t CrsfLite::crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    crc ^= *data++;
    for (uint8_t i = 0; i < 8; i++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

bool CrsfLite::update() {
  bool gotRc = false;

  while (_port.available() > 0) {
    uint8_t b = (uint8_t)_port.read();

    if (_rxPos == 0) {
      if (!isSyncByte(b)) continue;          // 동기 바이트를 찾을 때까지 버림
      _rx[_rxPos++] = b;
      continue;
    }

    if (_rxPos == 1) {
      // 길이 = 타입 + 페이로드 + CRC, 프레임 전체(주소+길이 포함)는 64B 이하
      if (b < 2 || b > MAX_FRAME - 2) {
        _rxPos = 0;
        if (isSyncByte(b)) _rx[_rxPos++] = b;  // 이 바이트가 새 프레임의 시작일 수 있음
        continue;
      }
      _rx[_rxPos++] = b;
      continue;
    }

    _rx[_rxPos++] = b;
    if (_rxPos >= (uint8_t)(_rx[1] + 2)) {
      const uint8_t len = _rx[1];
      if (crc8(&_rx[2], len - 1) == _rx[len + 1]) {
        if (_rx[2] == TYPE_RC_CHANNELS) gotRc = true;
        handleFrame();
      } else {
        _crcErrors++;
      }
      _rxPos = 0;
    }
  }

  // 수신기는 RC 프레임 사이의 빈 시간에 FC 텔레메트리를 받는다.
  if (gotRc) sendPendingTelemetry();

  return gotRc;
}

void CrsfLite::handleFrame() {
  const uint8_t  type       = _rx[2];
  const uint8_t *p          = &_rx[3];
  const uint8_t  payloadLen = _rx[1] - 2;

  if (type == TYPE_RC_CHANNELS && payloadLen == RC_PAYLOAD_LEN) {
    // 16채널 x 11bit, LSB 우선 패킹
    uint32_t bits = 0;
    uint8_t  bitCount = 0;
    uint8_t  idx = 0;
    for (uint8_t ch = 0; ch < CH_COUNT; ch++) {
      while (bitCount < 11) {
        bits |= (uint32_t)p[idx++] << bitCount;
        bitCount += 8;
      }
      _ch[ch] = bits & 0x07FF;
      bits >>= 11;
      bitCount -= 11;
    }
    _lastRcMs = millis();
    _rcFrames++;
  }
  else if (type == TYPE_LINK_STATISTICS && payloadLen == LINK_PAYLOAD_LEN) {
    _link.uplinkRssi1   = p[0];
    _link.uplinkRssi2   = p[1];
    _link.uplinkLq      = p[2];
    _link.uplinkSnr     = (int8_t)p[3];
    _link.activeAntenna = p[4];
    _link.rfMode        = p[5];
    _link.uplinkTxPower = p[6];
    _link.downlinkRssi  = p[7];
    _link.downlinkLq    = p[8];
    _link.downlinkSnr   = (int8_t)p[9];
    _hasLinkStats = true;
  }
}

uint16_t CrsfLite::channelRaw(uint8_t ch) const {
  if (ch < 1 || ch > CH_COUNT) return CH_CENTER_RAW;
  return _ch[ch - 1];
}

uint16_t CrsfLite::channelUs(uint8_t ch) const {
  // 172 → 988us, 992 → 1500us, 1811 → 2012us  (us = 1500 + (raw - 992) * 5/8)
  int32_t raw = channelRaw(ch);
  return (uint16_t)(1500 + ((raw - (int32_t)CH_CENTER_RAW) * 5) / 8);
}

bool CrsfLite::linkUp(uint32_t timeoutMs) const {
  if (_rcFrames == 0) return false;
  if (millis() - _lastRcMs > timeoutMs) return false;
  if (_hasLinkStats && _link.uplinkLq == 0) return false;
  return true;
}

static void putBE32(uint8_t *d, int32_t v) {
  d[0] = (uint8_t)(v >> 24); d[1] = (uint8_t)(v >> 16); d[2] = (uint8_t)(v >> 8); d[3] = (uint8_t)v;
}
static void putBE16(uint8_t *d, uint16_t v) {
  d[0] = (uint8_t)(v >> 8); d[1] = (uint8_t)v;
}

void CrsfLite::setGps(int32_t lat1e7, int32_t lon1e7, uint16_t speedKmh10,
                      uint16_t headingCdeg, int32_t altM, uint8_t sats) {
  int32_t alt = altM + 1000;                 // CRSF 고도: m + 1000 오프셋
  if (alt < 0)      alt = 0;
  if (alt > 0xFFFF) alt = 0xFFFF;

  putBE32(&_gpsPayload[0],  lat1e7);
  putBE32(&_gpsPayload[4],  lon1e7);
  putBE16(&_gpsPayload[8],  speedKmh10);
  putBE16(&_gpsPayload[10], headingCdeg);
  putBE16(&_gpsPayload[12], (uint16_t)alt);
  _gpsPayload[14] = sats;
  _gpsPending = true;
}

void CrsfLite::sendPendingTelemetry() {
  if (!_gpsPending) return;

  uint8_t frame[GPS_PAYLOAD_LEN + 4];
  frame[0] = ADDR_FLIGHT_CONTROLLER;
  frame[1] = GPS_PAYLOAD_LEN + 2;            // 타입 + 페이로드 + CRC
  frame[2] = TYPE_GPS;
  memcpy(&frame[3], _gpsPayload, GPS_PAYLOAD_LEN);
  frame[3 + GPS_PAYLOAD_LEN] = crc8(&frame[2], GPS_PAYLOAD_LEN + 1);

  _port.write(frame, sizeof(frame));         // 19B @420kbps ≈ 0.45ms (TX 버퍼 사용, 비차단)
  _gpsPending = false;
  _telemSent++;
}
