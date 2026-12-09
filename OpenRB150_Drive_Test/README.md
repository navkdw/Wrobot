# OpenRB150_Drive_Test — 벽면로버 주행 테스트 스케치

`OpenRB150_Full_Control.ino` 에서 **주행 기능만** 분리한 1단계 시험용 스케치입니다.
IMU(BMI160), ToF(VL6180X), 다이나믹셀 로봇팔, 그라인더/펌프, HC-12 는 포함하지 않으므로
주행계(RC 수신 → ESC → 모터)만 단독으로 안전하게 확인할 수 있습니다.

## 1. 하드웨어 / 배선

| 기능 | OpenRB-150 핀 | 연결 대상 | 비고 |
|---|---|---|---|
| PPM 입력 | **Pin 6** | Radiolink R8FM PPM/SBUS 출력 신호선 | R8FM 을 **PPM 모드**로 설정 (내부 풀업 사용) |
| 주행 ESC | **Pin 4** | 2-WAY ESC #1 신호선 | CH3 로 제어 |
| 조향 ESC | **Pin 5** | 2-WAY ESC #2 신호선 | CH4 로 제어 |
| GND | GND | 수신기 GND, 각 ESC GND | **반드시 공통 접지** |
| 수신기 전원 | 5V | R8FM VCC | ESC 의 BEC 5V 를 OpenRB 5V 에 직접 물리지 말 것 |

- ESC 신호는 표준 서보 PWM(50Hz, 1000~2000µs, 중립 1500µs)입니다.
- 첫 시험은 **바퀴를 지면에서 띄운 상태**(로버를 받침대에 올림)에서 하세요.

## 2. 조종기 채널

| 채널 | 용도 | 동작 |
|---|---|---|
| CH3 | 주행 (전/후진) | 스틱 → Pin 4 |
| CH4 | 조향 (좌/우) | 스틱 → Pin 5 |
| CH7 | **활성 스위치** | 1100~1900µs 범위일 때만 동작. 범위 밖(OFF 위치)이면 즉시 정지/디스암 |

> CH3 이 스로틀 스틱처럼 스프링 복귀가 없는 스틱이면, 아밍 전에 스틱을 **가운데(1500µs)** 에 맞춰야 합니다. 가운데가 정지, 위가 전진, 아래가 후진입니다.

CH7 범위 기준(1100~1900µs)은 `OpenRB150_Full_Control.ino` 의 `Ocu` 판정(CH6)과 같은 값입니다. 송신기에서 CH7 스위치를
"동작" 위치일 때 1100~1900µs, "정지" 위치일 때 그 범위 밖(예: 1000µs 이하 또는 2000µs 이상, 엔드포인트 확장)이 되도록 설정하세요.

## 3. 안전 기능

- **부팅 시 중립**: `setup()` 에서 가장 먼저 두 ESC 에 1500µs 를 출력합니다.
- **페일세이프**: 아래 중 하나라도 해당되면 즉시 두 ESC 를 중립으로 하고 **디스암**합니다.
  - PPM 프레임이 100ms(`PPM_TIMEOUT_US`) 이상 수신되지 않음 (수신기 신호 끊김/전원 차단)
  - CH7 활성 스위치가 범위 밖
- **3초 아밍**: 링크 정상 + CH7 ON + CH3/CH4 스틱이 중립(±`ARM_NEUTRAL_BAND`)인 상태를
  3초(`ARM_HOLD_MS`) 연속 유지해야 출력이 허용됩니다. 그 사이 스틱이 움직이면 카운트가 다시 시작됩니다.
  페일세이프로 디스암된 뒤에는 다시 3초 아밍을 거쳐야 합니다.
- **출력 제한**: `DRIVE_LIMIT`(기본 30%) / `STEER_LIMIT`(기본 30%) 로 ESC 출력 폭을 제한합니다.
  30% 이면 펄스 범위가 1350~1650µs 로 제한됩니다.

## 4. 주요 파라미터 (스케치 상단 `#define`)

| 이름 | 기본값 | 설명 |
|---|---|---|
| `DRIVE_LIMIT` | 30 | 주행 최대 출력 [%] (0~100) |
| `STEER_LIMIT` | 30 | 조향 최대 출력 [%] (0~100) |
| `DRIVE_REVERSE` / `STEER_REVERSE` | 0 | 1 로 하면 방향 반전 |
| `CH_DRIVE` / `CH_STEER` / `CH_ENABLE` | 3 / 4 / 7 | 채널 할당 |
| `STICK_DEADBAND` | 10 | 스틱 중립 데드밴드 (-400~400 스케일) |
| `ARM_NEUTRAL_BAND` | 30 | 아밍 시 중립 판정 허용폭 |
| `ARM_HOLD_MS` | 3000 | 아밍 대기 시간 [ms] |
| `PPM_TIMEOUT_US` | 100000 | PPM 끊김 판정 시간 [µs] |
| `ESC_SPAN_US` | 500 | 100% 출력 시 중립 대비 펄스 폭 [µs] |

## 5. 빌드 / 업로드

1. Arduino IDE → 환경설정 → 추가 보드 관리자 URL 에
   `https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json` 추가
2. 보드 매니저에서 **OpenRB-150** 설치, 보드로 `OpenRB-150` 선택
3. 라이브러리: `Servo` (Arduino 기본, 1.3.0 에서 확인)
4. `OpenRB150_Drive_Test.ino` 를 열고 업로드

arduino-cli 사용 시:

```sh
arduino-cli core install OpenRB-150:samd --additional-urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json
arduino-cli lib install Servo
arduino-cli compile -b OpenRB-150:samd:OpenRB-150 OpenRB150_Drive_Test
arduino-cli upload  -b OpenRB-150:samd:OpenRB-150 -p <포트> OpenRB150_Drive_Test
```

## 6. 테스트 절차

1. **ESC 캘리브레이션 확인**: 2-WAY ESC 가 1500µs 를 중립으로 인식하는지 ESC 설명서대로 확인합니다.
2. **로버를 받침대에 올려** 바퀴가 지면에 닿지 않게 합니다.
3. 송신기 전원 ON, CH7 스위치는 **OFF**, 스틱 중립.
4. OpenRB-150 을 USB 로 연결하고 시리얼 모니터(115200bps)를 엽니다. 이어서 ESC/모터 전원을 켭니다.
5. 시리얼 출력에서 `link=1` 과 CH1~CH8 값이 1000~2000 근처로 나오는지 확인합니다.
   스틱을 움직여 CH3/CH4 가 변하는지, CH7 스위치에 따라 `en` 이 0/1 로 바뀌는지 확인합니다.
6. 스틱 중립에서 CH7 을 **ON** → 3초 후 `[ARM] ARMED` 메시지 확인.
7. CH3 를 천천히 올려 바퀴 회전 방향과 `out D` 값(1500~1650)을 확인합니다. 방향이 반대면 `DRIVE_REVERSE` 를 1 로.
8. CH4 로 조향도 같은 방법으로 확인합니다 (`STEER_REVERSE`).
9. **페일세이프 확인**
   - 주행 중 CH7 을 OFF → 즉시 정지, `[FAILSAFE] CH7 스위치 OFF` 메시지
   - 주행 중 송신기 전원 OFF → 0.1초 이내 정지, `[FAILSAFE] PPM 수신 끊김` 메시지
   - 복구 후 스틱 중립 3초 유지 전에는 움직이지 않는지 확인
10. 받침대 시험이 끝나면 평지 → 벽면 순으로 시험하고, 필요할 때만 `DRIVE_LIMIT` 를 단계적으로 올립니다.

### 시리얼 출력 예

```
CH1-8 1500 1502 1500 1498 1500 1500 1500 1500 | link=1 en=1 arm=1 | cmd D=   0 S=   0 | out D=1500 S=1500
```

## 7. 컴파일 검증

`robotis:samd:OpenRB-150` (OpenRB-150 코어 0.2.1 소스) + Servo 1.3.0 으로 `--warnings all` 컴파일 통과,
스케치 자체 경고 없음. 플래시 19,644 B (7%), RAM 4,204 B (12%).
검증 환경의 컴파일러는 보드 패키지 기본(GCC 7-2017q4)이 아닌 GCC 13.2 였으므로,
IDE 에서 다시 한 번 컴파일해 보는 것을 권장합니다. 실제 보드 업로드/동작 시험은 아직 하지 않았습니다.
