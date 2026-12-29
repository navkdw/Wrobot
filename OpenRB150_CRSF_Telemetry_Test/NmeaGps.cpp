#include "NmeaGps.h"

bool NmeaGps::encode(char c) {
  if (c == '$') {                      // 새 문장 시작
    _inSentence = true;
    _len = 0;
    return false;
  }
  if (!_inSentence) return false;

  if (c == '\r' || c == '\n') {
    _inSentence = false;
    _line[_len] = '\0';
    return parseLine();
  }

  if (_len >= LINE_MAX - 1) {          // 너무 긴 문장은 버림
    _inSentence = false;
    return false;
  }
  _line[_len++] = c;
  return false;
}

int8_t NmeaGps::hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool NmeaGps::parseLine() {
  // 체크섬 확인: '$' 와 '*' 사이 XOR
  char *star = strchr(_line, '*');
  if (star == nullptr || (star - _line) + 3 > _len) return false;

  uint8_t sum = 0;
  for (char *p = _line; p < star; p++) sum ^= (uint8_t)*p;
  int8_t hi = hexVal(star[1]), lo = hexVal(star[2]);
  if (hi < 0 || lo < 0 || sum != (uint8_t)((hi << 4) | lo)) {
    _checksumErrors++;
    return false;
  }
  *star = '\0';
  _len = (uint8_t)(star - _line);

  // 문장 ID: "GPGGA", "GNRMC" ... → 토커 2자 다음 3자로 판별
  if (_len < 5) return false;
  const char *type = &_line[2];
  if (strncmp(type, "GGA", 3) == 0) { parseGga(); _sentences++; return true; }
  if (strncmp(type, "RMC", 3) == 0) { parseRmc(); _sentences++; return true; }
  return false;
}

bool NmeaGps::field(uint8_t idx, const char *&start, uint8_t &len) const {
  const char *p = _line;
  for (uint8_t i = 0; i < idx; i++) {
    p = strchr(p, ',');
    if (p == nullptr) return false;
    p++;
  }
  const char *end = strchr(p, ',');
  if (end == nullptr) end = _line + _len;
  start = p;
  len = (uint8_t)(end - p);
  return true;
}

// "123.4567" 같은 10진수를 decimals 자리 고정소수점 정수로 (예: decimals=2 → 12345)
int32_t NmeaGps::parseFixed(const char *s, uint8_t len, uint8_t decimals, bool &ok) {
  ok = false;
  if (len == 0) return 0;
  bool neg = false;
  uint8_t i = 0;
  if (s[0] == '-') { neg = true; i = 1; }

  int32_t v = 0;
  int8_t  fracDigits = -1;              // -1: 소수점 전
  bool    anyDigit = false;
  for (; i < len; i++) {
    char c = s[i];
    if (c == '.') { if (fracDigits >= 0) return 0; fracDigits = 0; continue; }
    if (c < '0' || c > '9') return 0;
    if (fracDigits >= decimals) continue;   // 필요 이상 자리는 버림
    v = v * 10 + (c - '0');
    if (fracDigits >= 0) fracDigits++;
    anyDigit = true;
  }
  if (!anyDigit) return 0;
  if (fracDigits < 0) fracDigits = 0;
  for (; fracDigits < decimals; fracDigits++) v *= 10;
  ok = true;
  return neg ? -v : v;
}

// NMEA 좌표 "ddmm.mmmmmmm" / "dddmm.mmmmmmm" → 도 x 1e7
bool NmeaGps::parseCoord(const char *s, uint8_t len, char hemi, int32_t &out1e7) {
  if (len < 4) return false;
  const char *dot = (const char *)memchr(s, '.', len);
  uint8_t intLen = dot ? (uint8_t)(dot - s) : len;
  if (intLen < 3) return false;

  // 정수부 앞쪽 = 도, 마지막 두 자리 = 분
  int32_t deg = 0;
  for (uint8_t i = 0; i < intLen - 2; i++) {
    if (s[i] < '0' || s[i] > '9') return false;
    deg = deg * 10 + (s[i] - '0');
  }

  // 분 (소수점 이하 7자리까지) → 분 x 1e7
  bool ok;
  int64_t min1e7 = parseFixed(s + intLen - 2, len - (intLen - 2), 7, ok);
  if (!ok) return false;

  int64_t v = (int64_t)deg * 10000000LL + (min1e7 + 30) / 60;   // 반올림
  if (hemi == 'S' || hemi == 'W') v = -v;
  out1e7 = (int32_t)v;
  return true;
}

// $xxGGA,hhmmss.ss,llll.ll,a,yyyyy.yy,a,q,nn,h.h,a.a,M,g.g,M,...
void NmeaGps::parseGga() {
  const char *s; uint8_t n;
  bool ok;

  uint8_t quality = 0;
  if (field(6, s, n) && n > 0) quality = (uint8_t)parseFixed(s, n, 0, ok);
  _d.fixQuality = quality;

  if (field(7, s, n) && n > 0) {
    int32_t v = parseFixed(s, n, 0, ok);
    if (ok) _d.sats = (uint8_t)constrain(v, 0, 255);
  }
  if (field(8, s, n) && n > 0) {
    int32_t v = parseFixed(s, n, 2, ok);
    if (ok) _d.hdop100 = (uint16_t)constrain(v, 0, 65535);
  }

  if (quality == 0) return;             // 위치 미확정이면 좌표는 갱신하지 않음

  const char *ls, *hs; uint8_t ln, hn;
  int32_t lat, lon;
  if (!field(2, ls, ln) || !field(3, hs, hn) || hn == 0) return;
  if (!parseCoord(ls, ln, hs[0], lat)) return;
  if (!field(4, ls, ln) || !field(5, hs, hn) || hn == 0) return;
  if (!parseCoord(ls, ln, hs[0], lon)) return;

  _d.lat1e7 = lat;
  _d.lon1e7 = lon;
  if (field(9, s, n) && n > 0) {
    int32_t alt = parseFixed(s, n, 2, ok);
    if (ok) _d.altCm = alt;
  }
  _d.hasPosition = true;
  _d.lastFixMs = millis();
}

// $xxRMC,hhmmss.ss,A,llll.ll,a,yyyyy.yy,a,x.x(knots),x.x(course),ddmmyy,...
void NmeaGps::parseRmc() {
  const char *s; uint8_t n;
  bool ok;
  if (!field(2, s, n) || n == 0 || s[0] != 'A') return;   // V = 무효

  if (field(7, s, n) && n > 0) {
    int32_t knots1000 = parseFixed(s, n, 3, ok);
    // 1 knot = 1.852 km/h → km/h x 10 = knots x 18.52
    if (ok) _d.speedKmh10 = (uint16_t)constrain((knots1000 * 1852L + 50000L) / 100000L, 0L, 65535L);
  }
  if (field(8, s, n) && n > 0) {
    int32_t c100 = parseFixed(s, n, 2, ok);
    if (ok) _d.headingCdeg = (uint16_t)(((c100 % 36000) + 36000) % 36000);
  }
}
