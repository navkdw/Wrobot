# 초음파검사 벽면로봇 개발

선체와 화학 플랜트 강판의 초음파(UT) 두께계측을 사람 대신 수행하는 원격조종 벽면로봇입니다.
이 저장소에는 OpenRB-150 기반 벽면로버 펌웨어와 단계별 시험 스케치를 모았습니다.

- 사업계획서: [초음파(UT) 검사 로봇 사업계획서 — 선체·화학 플랜트](https://claude.ai/artifact/28f5mUqLXrUBDCAFEQY3ou)
- 펌웨어 범위: RC 주행, IMU, ToF 근접 감지, 다이나믹셀 2축 툴 암, 그라인더·젤 펌프, 텔레메트리
  (RTK GPS 자율주행은 계획 단계)

## 구성

| 폴더 | 용도 | 비고 |
|---|---|---|
| [`OpenRB150_Full_Control`](OpenRB150_Full_Control) | 통합 제어 스케치 | PPM 주행, 장애물 전진 차단, IMU 중력 보정(CH8), 다이나믹셀 시퀀스, HC-12 텔레메트리 |
| [`OpenRB150_Drive_Test`](OpenRB150_Drive_Test) | 1단계: 주행만 시험 | 3초 아밍, 출력 제한, 페일세이프 |
| [`OpenRB150_DXL_Seq_Test`](OpenRB150_DXL_Seq_Test) | 2단계: 다이나믹셀 시퀀스만 시험 | 조종기 없이 USB 시리얼 명령으로 조작, 도구는 기본 드라이런 |
| [`OpenRB150_CRSF_Telemetry_Test`](OpenRB150_CRSF_Telemetry_Test) | CRSF 수신 + GPS 텔레메트리 시험 | 모터 구동 안 함 |
| [`tools/crsf_telemetry_pc`](tools/crsf_telemetry_pc) | PC용 CRSF 텔레메트리 수신 (Python) | EdgeTX USB VCP |
| [`docs/RC_PPM_channel_read.md`](docs/RC_PPM_channel_read.md) | PPM 채널 읽기 설명 | 예제: [`examples/RC_ppmchannel_read03`](examples/RC_ppmchannel_read03) |

## 하드웨어 핀 배치 (OpenRB-150)

| 기능 | 핀 / 포트 |
|---|---|
| 그라인더 / 젤 펌프 | Pin 2 / Pin 3 |
| 주행 ESC / 조향 ESC | Pin 4 / Pin 5 |
| PPM 수신 (Radiolink R8FM) | Pin 6 |
| VL6180X SHDN 좌 / 우 | Pin 9 / Pin 10 |
| I2C (BMI160 0x68, VL6180X 0x30·0x29) | SDA Pin 11, SCL Pin 12 |
| HC-12 또는 CRSF 수신기 | Serial3 (RX Pin 13, TX Pin 14) — 둘 중 하나만 연결 |
| 다이나믹셀 ID 0, ID 1 | Serial1 (DXL TTL 포트), 57600bps, Protocol 2.0 |

## RC 채널 배정 (PPM)

| 채널 | 용도 |
|---|---|
| CH3 | 주행 (전/후진) |
| CH4 | 조향 |
| CH5 | 시퀀스 실행 스위치 |
| CH6 | 시퀀스 세트 선택 (1·2 / 3·4) |
| CH7 | 조종 허용 스위치 (1100~1900µs 일 때만 동작) |
| CH8 | 중력 보정 ON/OFF (통합 제어) |

## 권장 시험 순서

1. `OpenRB150_Drive_Test` — 바퀴를 띄우고 주행·조향·페일세이프 확인
2. `OpenRB150_DXL_Seq_Test` — 한 단계씩 실행 모드로 툴 암 각도 확인 후 도구 실구동
3. `OpenRB150_Full_Control` — 통합 동작, 장애물 차단과 중력 보정은 낮은 게인부터

각 스케치는 Arduino IDE에서 보드 `ROBOTIS OpenRB-150` 으로 빌드합니다.
필요 라이브러리: `Dynamixel2Arduino`, `Adafruit_VL6180X` (통합 제어), `Servo`.
