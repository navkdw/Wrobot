# OpenRB150_CRSF_Telemetry_Test: CRSF 수신 + GPS 텔레메트리 시험 스케치

송수신기를 PPM(Radiolink R8FM)에서 **텔레메트리가 되는 CRSF**(ExpressLRS / TBS Crossfire)로 바꾸기 위한 시험용 스케치입니다.

- OpenRB-150 **Serial3**로 CRSF 수신기와 연결해 조종 신호 16채널을 받습니다.
- GPS 정보를 **CRSF GPS 텔레메트리 프레임(0x02)**으로 수신기에 보내 조종기 화면에 표시합니다.
- **모터/ESC는 구동하지 않습니다.** 채널값과 링크 상태, GPS 값은 시리얼 모니터에서만 확인합니다.

## 1. 하드웨어 / 배선

| 기능 | OpenRB-150 | 연결 대상 | 비고 |
|---|---|---|---|
| CRSF RX | **Pin 13** (Serial3 RX, SERCOM5) | 수신기 **TX** | 교차 연결 |
| CRSF TX | **Pin 14** (Serial3 TX, SERCOM5) | 수신기 **RX** | 텔레메트리 송신선. 이 선이 없으면 텔레메트리가 안 됩니다 |
| 수신기 전원 | 5V / GND | 수신기 5V / GND | ELRS 수신기 신호는 3.3V 로직이라 OpenRB-150(3.3V)과 바로 연결 가능 |
| GPS TX → | **Serial2 RX** (4핀 UART 커넥터, SERCOM4) | GPS 모듈 TX | `GPS_SOURCE 1` 일 때만 사용 |
| GPS RX ← | **Serial2 TX** | GPS 모듈 RX | NMEA 만 읽으므로 생략 가능 |
| GND | GND | 수신기, GPS | 공통 접지 |

- 포트 매핑은 OpenRB-150 보드 패키지 `variants/OpenRB-150/variant.h` 기준입니다.
  `Serial3`은 TX=14, RX=13 (SERCOM5)이고, `Serial2`는 4핀 UART (SERCOM4, 내부 핀 28/29)입니다.
  `Serial1`은 다이나믹셀 전용이라 사용하지 않습니다. `Serial`은 USB 입니다.
- **주의:** 기존 `OpenRB150_Full_Control.ino`는 Serial3(Pin 13/14)을 **HC-12** 용으로 씁니다.
  통합할 때 CRSF를 Serial3에 두면 HC-12는 다른 포트로 옮기거나 빼야 합니다.
  (CRSF 텔레메트리가 HC-12 상태 송신 역할을 대신할 수 있습니다.)

## 2. 수신기 / 조종기 설정

- **수신기 출력:** CRSF (ELRS 수신기는 기본값), 보레이트 **420000** (`CRSF_BAUD`).
  ELRS 3.x 웹 UI에서 보레이트를 바꿨다면 `CRSF_BAUD`도 같게 맞추세요.
- **텔레메트리:** ELRS 송신 모듈 Lua 에서 `Telem Ratio`를 Off 가 아닌 값(예: Std, 1:16)으로 설정합니다.
- **EdgeTX / OpenTX:** MODEL → TELEMETRY → **Discover new sensors** 를 누르면
  `GPS`, `GSpd`, `Hdg`, `Alt`, `Sats` 센서가 생기고, 링크 센서(`1RSS`, `RQly` 등)는 수신기가 자동으로 보냅니다.

## 3. 주요 설정 (스케치 상단 `#define`)

| 이름 | 기본값 | 설명 |
|---|---|---|
| `CRSF_USE_LIBRARY` | 0 | 0 = 내장 `CrsfLite` (라이브러리 불필요), 1 = CRSFforArduino 라이브러리 (아래 4장 패치 필요) |
| `CRSF_SERIAL` / `CRSF_BAUD` | Serial3 / 420000 | CRSF 포트와 속도 |
| `GPS_SOURCE` | 0 | 0 = 더미 GPS (기준점 주위 반경 10m 원, 60초 주기), 1 = Serial2 NMEA GPS |
| `GPS_SERIAL` / `GPS_BAUD` | Serial2 / 9600 | u-blox M8N 기본 9600, F9P(RTK)는 보통 38400 또는 115200 |
| `LINK_TIMEOUT_MS` | 100 | 이 시간 동안 RC 프레임이 없으면 링크 끊김(페일세이프) |
| `TELEM_PERIOD_MS` | 200 | GPS 텔레메트리 갱신 주기 (5Hz) |
| `GPS_STALE_MS` | 2000 | 유효 GGA 가 이 시간 이상 없으면 위성 수 0 으로 송신 (조종기에서 No fix) |
| `DUMMY_LAT_DEG` / `DUMMY_LON_DEG` / `DUMMY_ALT_M` | 37.5665 / 126.9780 / 50 | 더미 GPS 기준점 |

NMEA 파서는 `$xxGGA`(위치, 고도, 위성 수, 품질)와 `$xxRMC`(속도, 진행방향)만 읽고, 토커 ID(GP/GN/GL 등)는 가리지 않습니다.
GGA 품질값 4(RTK Fixed), 5(RTK Float)도 그대로 보관하므로 다음 단계 RTK 작업에 쓸 수 있습니다.

## 4. CRSFforArduino 라이브러리 관련 (중요)

요청대로 **CRSFforArduino**(ZZ-Cat, 2025.12.11 버전)를 먼저 검토했고, 스케치는 `CRSF_USE_LIBRARY 1`로 이 라이브러리를 쓸 수 있게 되어 있습니다.
그런데 확인해 보니 문제가 두 가지 있어서 **기본값은 내장 구현(`CrsfLite`)**으로 두었습니다.

1. **OpenRB-150 을 미지원 보드로 판정합니다.** 라이브러리는 USB VID 로 보드를 가리는데,
   ROBOTIS VID `0x2F5D`는 목록에 없어 `DEVBOARD_IS_INCOMPATIBLE`이 되고 **`begin()`이 false 를 반환**합니다
   (컴파일할 때 `The target board is unknown` 경고가 나옵니다). 스케치는 이 경우 시리얼에 오류를 출력하고 멈춥니다.
2. **GPS 위경도를 `float`로 받습니다.** float 는 유효숫자가 약 7자리라 경도 126.x° 에서 약 1m 단위로 잘립니다.
   RC 시험에는 문제없지만 RTK(cm 급) 단계에서는 맞지 않습니다. 내장 구현은 도 x 1e7 정수 그대로 보냅니다.

그 밖에 라이브러리는 GPL 계열인 **AGPL-3.0** 라이선스이므로, 펌웨어를 외부에 배포할 계획이 있다면 고려가 필요합니다.

### 라이브러리를 쓰려면 (패치)

1. Arduino IDE 라이브러리 매니저에서 `CRSFforArduino` 설치
2. `Arduino/libraries/CRSFforArduino/src/hal/CompatibilityTable/CompatibilityTable.cpp` 를 열고,
   SAMD 구간의 `#else // Unable to verify the vendor ID. Board is incompatible.` **바로 위에** 다음 3줄을 추가:

   ```cpp
   // ROBOTIS OpenRB-150 (SAMD21G18A)
   #elif USB_VID == 0x2F5D
           device.type.devboard = DEVBOARD_IS_PERMISSIVELY_INCOMPATIBLE_UNKNOWN_BOARD;
   ```

   (SAMD21 48MHz 이므로 "알 수 없는 보드지만 시도"로 처리되어 `begin()`이 true 를 반환합니다.)
3. 스케치에서 `CRSF_USE_LIBRARY`를 1 로 변경

라이브러리 모드에서는 텔레메트리가 자세/기압고도/배터리/GPS 를 번갈아 보내므로 GPS 갱신이 내장 구현보다 느립니다.
송신 횟수(`tlm#`)와 CRC 오류 수는 라이브러리가 제공하지 않아 0 으로 표시됩니다.

## 5. 빌드 / 업로드

1. Arduino IDE 에 OpenRB-150 보드 패키지 설치
   (`https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json`)
2. 보드로 `OpenRB-150` 선택
3. `OpenRB150_CRSF_Telemetry_Test.ino`를 열고 업로드 (같은 폴더의 `CrsfLite.*`, `NmeaGps.*`가 함께 빌드됩니다)

```sh
arduino-cli compile -b OpenRB-150:samd:OpenRB-150 OpenRB150_CRSF_Telemetry_Test
arduino-cli upload  -b OpenRB-150:samd:OpenRB-150 -p <포트> OpenRB150_CRSF_Telemetry_Test
```

## 6. 시험 절차

1. 조종기와 수신기를 바인드하고, 배선 후 OpenRB-150 을 USB 로 연결합니다.
2. 시리얼 모니터(115200bps)를 엽니다.
3. 조종기 전원을 켜면 `[LINK] CRSF 링크 연결`이 출력되고, `link=1`, `RSSI`/`LQ` 값, `rc#`(수신 프레임 수)가 계속 증가해야 합니다.
4. 스틱/스위치를 움직여 CH1~CH8 값이 988~2012µs 범위에서 변하는지 확인합니다.
5. 조종기 TELEMETRY 화면에서 **Discover new sensors** → GPS 센서가 생기고 값이 갱신되는지 확인합니다.
   더미 모드라면 서울시청 근처 좌표가 원을 그리며 바뀌고, `Sats 12`, 속도 약 3.8km/h 로 보입니다.
6. 조종기 전원을 끄면 0.1초 안에 `[LINK] CRSF 링크 끊김 (FAILSAFE)`이 출력되는지 확인합니다.
   (ELRS 수신기는 페일세이프 때 기본적으로 프레임 송신을 멈추므로 타임아웃으로 감지합니다.)
7. `GPS_SOURCE 1`로 바꾸고 GPS 모듈을 Serial2 에 연결해 실제 위치가 조종기에 표시되는지 확인합니다.

### 시리얼 출력 예

```
CH1-8 1500 1500  988 1500  988 1500 1500 1500 | link=1 RSSI -42 LQ 100 SNR 9 rc#=5321 crcErr=0 | GPS RTK-FIX sat=12 37.5665812,126.9780561 alt=50.0 spd=3.8 hdg=144.0 | tlm#=212
```

## 7. 검증 내역

- `robotis:samd:OpenRB-150` (OpenRB-150 코어 GitHub 소스) + arm-none-eabi-gcc 13.2 로 `--warnings all` 컴파일 통과, 스케치 경고 없음.
  - 내장 구현 + 더미 GPS: 플래시 35,196 B (13%), RAM 4,156 B (12%)
  - 라이브러리(CRSFforArduino 2025.12.11, 위 패치 적용) + NMEA GPS: 플래시 38,464 B (14%)
- PC 에서 `CrsfLite`/`NmeaGps`를 단위 시험: 16채널 언패킹, 링크 통계, CRC 오류 거부, GPS 프레임 CRC,
  NMEA 체크섬, 남/서반구 좌표, 음수 고도, 노픽스 처리 확인.
- 보드 패키지 기본 컴파일러(GCC 7-2017q4)가 아닌 13.2 로 확인했으므로 IDE 에서 한 번 더 컴파일해 보는 것을 권장합니다.
  **실제 수신기/조종기 연결 시험은 아직 하지 않았습니다.**
