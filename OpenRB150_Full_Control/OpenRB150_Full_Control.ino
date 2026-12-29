/*************************************************************************************************
 * 무선 원격조종 로봇 최종 통합 제어 스케치 (OpenRB-150 전용) - 수정판 + 장애물 비상정지
 *
 * - 센서 파트:
 *   1) BMI160 6축 IMU (I2C 0x68 / 0x69 자동 탐색)
 *   2) 듀얼 VL6180X ToF (좌측 SHDN: Pin 9 -> 0x30, 우측 SHDN: Pin 10 -> 0x29)
 * - 구동 & 도구 파트:
 *   1) 사상 그라인더 (Pin 2), 젤 펌프 (Pin 3)
 *   2) 2-WAY ESC (Pin 4: 주행, Pin 5: 조향)
 *   3) Radiolink R8FM PPM (Pin 6, 외부 인터럽트)
 *   4) ROBOTIS Dynamixel (Serial1, ID 0, ID 1)
 *   5) HC-12 (HC12_SERIAL, TX: Pin 14, RX: Pin 13)
 *
 * 원본 대비 주요 변경점
 *   - 배열 선언 복구: ch[], comd10~41[16], b[12] (원본은 [] 가 빠져 컴파일 불가)
 *   - BMI160 바이트 조립 인덱스 복구 (LSB/MSB 순서)
 *   - PPM 수신 타임아웃(100ms) 추가: 수신기 신호 끊김 시 즉시 Failsafe
 *   - VL6180X 연속 측정(non-blocking) 모드로 변경: 20ms 루프 지연 제거
 *   - 다이나믹셀 시퀀스를 non-blocking 상태머신으로 변경
 *       (원본은 20ms마다 다음 단계로 넘어가 서보가 목표에 도달하지 못했고,
 *        delay(2000) 동안 Failsafe가 동작하지 않았음)
 *   - HC-12 송신 주기 100ms로 제한 (9600bps에서 20ms마다 ~55바이트 송신은 대역폭 초과)
 *   - [신규] 전방 장애물 감지 시 전진 자동 차단 (히스테리시스 + 연속 감지 확인)
 *   - HC-12 텔레메트리 snprintf 인자 누락 수정 (서식 11개 / 인자 8개 → A4~A6 추가)
 *************************************************************************************************/

#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <Dynamixel2Arduino.h>
#include "Adafruit_VL6180X.h"

// ===============================================================================================
// 1. 하드웨어 핀 및 상수 정의
// ===============================================================================================
#define GRIND_PIN         2
#define PUMP_PIN          3
#define ESC_DRIVE_PIN     4
#define ESC_STEER_PIN     5
#define PPM_PIN           6

#define SHDN_LEFT         9
#define SHDN_RIGHT        10

#define ADDR_VL_LEFT      0x30
#define ADDR_VL_RIGHT     0x29

// HC-12 포트: Pin 13/14 UART가 보드 패키지에서 Serial2/Serial3 중 어느 것으로
// 정의되어 있는지 OpenRB-150 variant.h 에서 확인 후 맞게 설정하세요.
#define HC12_SERIAL       Serial3

#define GM_off            0
#define GM_on             1
#define PM_off            2
#define PM_on             3

// BMI160 레지스터
#define BMI160_CHIP_ID_REG   0x00
#define BMI160_CHIP_ID       0xD1
#define BMI160_DATA_REG      0x0C   // GYR_X_L ~ ACC_Z_H (12 bytes)
#define BMI160_CMD_REG       0x7E

// 다이나믹셀
#define DXL_SERIAL        Serial1
const int   DXL_DIR_PIN          = -1;
const float DXL_PROTOCOL_VERSION = 2.0;

#define ID_0              0
#define ID_1              1
#define WP0               258
#define WP1               90

#define DZ3               10
#define DZ4               10

// PPM (Radiolink R8FM, PPM 모드, 8채널) - docs/RC_PPM_channel_read.md 참고
//   - Pin 6 (PA20, EXTINT4) FALLING 엣지 인터럽트, 엣지 간격(us) = 채널 값
//   - 간격 > 4000us 이면 Sync, 그 다음 간격부터 CH1 ~ CH8 순서
//   - 채널 용도: CH3 주행(전/후), CH4 조향, CH5 시퀀스 선택 스위치,
//                CH6 시퀀스 세트 선택, CH7 조종 허용(1100~1900us 일 때만 동작)
#define PPM_CH_NUM        8
#define PPM_SYNC_US       4000      // 이보다 긴 간격 = 프레임 시작(Sync)
#define PPM_TIMEOUT_US    100000UL  // 100ms 동안 프레임 없으면 수신 끊김 판정

// 루프/통신 주기
#define LOOP_PERIOD_MS    20
#define TELEMETRY_MS      100

// ---- 장애물 비상정지 파라미터 ----
// VL6180X 는 근거리(약 5~150mm) 센서입니다. 주행 속도에 맞게 조정하세요.
#define OBST_STOP_MM        80   // 이 거리 미만이면 장애물 판정 (전진 차단)
#define OBST_CLEAR_MM       110  // 이 거리 초과로 돌아와야 해제 (히스테리시스)
#define OBST_CONFIRM_CNT    3    // 연속 N회 새 측정에서 조건 만족 시 상태 전환 (노이즈 제거)
#define TOF_STALE_MS        200  // 이 시간 동안 새 측정이 없으면 센서 고장 판정
#define OBST_BLOCK_ON_FAULT 1    // 1: ToF 센서 고장 시에도 전진 차단 (안전 우선)
#define FORWARD_SIGN        1    // fvCH3 > 0 이 전진이면 1, 반대면 -1

// 시퀀스
#define SEQ_STEPS           16
#define SEQ_POS_TOL_DEG     3.0f
#define SEQ_MOVE_MIN_MS     60     // 목표 전송 직후 오판 방지용 최소 대기
#define SEQ_MOVE_TIMEOUT_MS 12000  // 저속 프로파일에서 최대 이동시간 고려
#define SEQ_PUMP_MS         100

// ===============================================================================================
// 2. 객체 및 전역 변수
// ===============================================================================================
Servo mservoD;
Servo mservoS;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

Adafruit_VL6180X vl_left  = Adafruit_VL6180X();
Adafruit_VL6180X vl_right = Adafruit_VL6180X();

uint8_t dist_left  = 255;
uint8_t dist_right = 255;
bool is_vl_left_ok  = false;
bool is_vl_right_ok = false;
unsigned long vl_left_last_ms  = 0;
unsigned long vl_right_last_ms = 0;

// 장애물 상태
bool obstacle   = false;   // 장애물로 인한 전진 차단 상태
bool tof_fault  = false;   // ToF 센서 고장/정지 상태
byte obst_cnt   = 0;
byte clear_cnt  = 0;

// BMI160
uint8_t bmi160_addr  = 0x68;
bool    bmi160_ready = false;
int16_t raw_gx, raw_gy, raw_gz;
int16_t raw_ax, raw_ay, raw_az;
float   ax = 0, ay = 0, az = 0;   // g      (기본 ±2g  : 16384 LSB/g)
float   gx = 0, gy = 0, gz = 0;   // deg/s  (기본 ±2000: 16.4 LSB/dps)

// PPM (ISR 공유 변수)
volatile uint16_t      ppm_ch[PPM_CH_NUM + 1] = { 0, 1500, 1500, 1500, 1500, 0, 1500, 0, 1500 };  // CH7(조종 허용)=0: 첫 프레임 전 정지
volatile uint8_t       ppm_idx = PPM_CH_NUM + 1;
volatile unsigned long ppm_last_frame_us = 0;

// RC 채널
int   valueCH1, valueCH2, valueCH3, valueCH4, valueCH5, valueCH6, valueCH7, valueCH8;
float avgCH1 = 1500, avgCH2 = 1500, avgCH3 = 1500, avgCH4 = 1500;
float avgCH5 = 1500, avgCH6 = 1500, avgCH7 = 1500, avgCH8 = 1500;
float preCH5 = 1500;
float fvCH3 = 0, fvCH4 = 0;

byte  Ocu  = 0;
byte  mode = 0;
byte  seq_step = 0;
unsigned long loop_timer = 0;
unsigned long telem_timer = 0;

// 다이나믹셀 시퀀스 테이블 (16단계)
//   comdX0 > 0 : 서보 이동 (ID0 각도, ID1 각도)
//   comdX0 == -1 : 그라인더 ON, comdX1 ms 유지 → OFF → 펌프 100ms
//   comdX0 == 0  : 그라인더 OFF, comdX1 ms 대기 → 펌프 100ms
const float comd10[SEQ_STEPS] = { WP0, 258,  -1,   0, 258, 168, 175, 168, 175, 168, 220, 220, 220,  78,  78,  78 };
const float comd11[SEQ_STEPS] = { WP1,  50,2000,  10,  90, 100, 100, 100, 100, 100,  80, 110,  80,  80, 130,  80 };
const float comd20[SEQ_STEPS] = { WP0,   0,   0, WP0, 168, 175, 168, 175, 168, 220, 220, 220,  78,  78,  78, WP0 };
const float comd21[SEQ_STEPS] = { WP1,  10,  10,  90, 100, 100, 100, 100, 100,  80, 110,  80,  80, 130,  80, WP1 };
const float comd30[SEQ_STEPS] = { WP0, 168, 168,  -1,   0, 168, 175, 168, 175, 168, 220, 220, 220, 348, 348, 348 };
const float comd31[SEQ_STEPS] = { WP1,  95,  50,2000,  10, 100, 100, 100, 100, 100,  80, 110,  80,  90, 130,  80 };
const float comd40[SEQ_STEPS] = { WP0,   0,   0,   0, 168, 175, 168, 175, 168, 220, 220, 220, 348, 348, 348, WP0 };
const float comd41[SEQ_STEPS] = { WP1,  10,  10,  10, 100, 100, 100, 100, 100,  80, 110,  80,  90, 130,  80, WP1 };

// 시퀀스 상태머신
enum SeqState { SEQ_IDLE, SEQ_EXEC, SEQ_WAIT_MOVE, SEQ_WAIT_TOOL, SEQ_WAIT_PUMP };
SeqState      seq_state = SEQ_IDLE;
const float*  seqT0 = nullptr;
const float*  seqT1 = nullptr;
unsigned long seq_t0  = 0;
unsigned long seq_dur = 0;
float goal0 = WP0, goal1 = WP1;

// 함수 원형
void read_me();
void GetvalCH();
void ServoP0(float setP, int speed);
void ServoP1(float setP, int speed);
void Gmotor(int m);
void HC12();
void initDualVL6180X();
bool readVL6180X();
void updateObstacle(bool new_sample);
bool initBMI160();
void readBMI160();
void startSequence(byte m);
void abortSequence(bool go_home);
void runSequence();
void nextStep();
bool servosArrived();

// ===============================================================================================
// 3. PPM ISR
// ===============================================================================================
void read_me() {
  static unsigned long t_prev = 0;
  unsigned long t  = micros();
  unsigned long iv = t - t_prev;
  t_prev = t;

  if (iv > PPM_SYNC_US) {           // Sync 구간 → 다음 펄스가 CH1
    ppm_idx = 1;
    ppm_last_frame_us = t;
    return;
  }
  if (ppm_idx >= 1 && ppm_idx <= PPM_CH_NUM) {
    if (iv >= 800 && iv <= 2200) {  // 비정상 펄스 무시
      ppm_ch[ppm_idx] = (uint16_t)iv;
    }
    ppm_idx++;
  }
}

// ===============================================================================================
// 4. setup()
// ===============================================================================================
void setup() {
  Serial.begin(115200);
  HC12_SERIAL.begin(9600);

  pinMode(GRIND_PIN, OUTPUT);
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(GRIND_PIN, LOW);
  digitalWrite(PUMP_PIN, LOW);

  // ESC는 가장 먼저 중립으로 (부팅 중 오동작 방지)
  mservoD.attach(ESC_DRIVE_PIN);
  mservoS.attach(ESC_STEER_PIN);
  mservoD.write(90);
  mservoS.write(90);

  pinMode(PPM_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PPM_PIN), read_me, FALLING);
  delay(100);

  Wire.begin();
  initDualVL6180X();
  bmi160_ready = initBMI160();

  dxl.begin(57600);
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);
  dxl.torqueOff(ID_0);
  dxl.torqueOff(ID_1);
  delay(100);

  dxl.setOperatingMode(ID_0, OP_POSITION);
  dxl.setOperatingMode(ID_1, OP_POSITION);
  dxl.writeControlTableItem(VELOCITY_LIMIT,   ID_0, 50);
  dxl.writeControlTableItem(PROFILE_VELOCITY, ID_0, 50);
  dxl.writeControlTableItem(VELOCITY_LIMIT,   ID_1, 26);
  dxl.writeControlTableItem(PROFILE_VELOCITY, ID_1, 26);
  dxl.torqueOn(ID_0);
  dxl.torqueOn(ID_1);

  ServoP0(WP0, 20);
  ServoP1(WP1, 20);

  Serial.print(F("VL6180X L/R: "));
  Serial.print(is_vl_left_ok); Serial.print('/'); Serial.println(is_vl_right_ok);
  Serial.print(F("BMI160: ")); Serial.println(bmi160_ready);

  delay(300);
  GetvalCH();
  preCH5 = avgCH5;
}

// ===============================================================================================
// 5. loop() (50Hz)
// ===============================================================================================
void loop() {
  if ((millis() - loop_timer) < LOOP_PERIOD_MS) return;
  loop_timer = millis();

  GetvalCH();
  bool new_tof = readVL6180X();
  updateObstacle(new_tof);
  if (bmi160_ready) readBMI160();

  if (Ocu == 1) {
    // CH5 스위치 모드 변경 판별
    if (abs(preCH5 - avgCH5) > 60) {
      byte req = 0;
      if (avgCH5 < 1300)      req = (avgCH6 < 1500) ? 1 : 2;
      else if (avgCH5 > 1700) req = (avgCH6 < 1500) ? 3 : 4;

      if (req == 0) {
        if (seq_state != SEQ_IDLE) abortSequence(true);  // 중립 = 시퀀스 중단 후 원위치
        mode = 0;
      } else if (seq_state == SEQ_IDLE) {
        startSequence(req);                              // 실행 중에는 새 시퀀스 무시
      }
      preCH5 = avgCH5;
    }

    if (mode == 0) {
      // ---- 수동 주행 + 장애물 전진 차단 ----
      float drive = fvCH3;
      bool block_fwd = obstacle || (OBST_BLOCK_ON_FAULT && tof_fault);
      if (block_fwd && (drive * FORWARD_SIGN) > 0) {
        drive = 0;                                       // 전진만 차단, 후진/조향은 허용
      }
      int drive_angle = map(int(drive), -400, 400, 0, 180);
      int steer_angle = map(int(fvCH4), -400, 400, 0, 180);
      mservoD.write(constrain(drive_angle, 0, 180));
      mservoS.write(constrain(steer_angle, 0, 180));
    } else {
      mservoD.write(90);
      mservoS.write(90);
      runSequence();
    }
  } else {
    // 조종기 수신 끊김: 모든 출력 정지, 시퀀스 중단 (서보는 현재 위치 유지)
    mservoD.write(90);
    mservoS.write(90);
    if (seq_state != SEQ_IDLE) abortSequence(false);
    Gmotor(GM_off);
    Gmotor(PM_off);
  }

  if ((millis() - telem_timer) >= TELEMETRY_MS) {
    telem_timer = millis();
    HC12();
  }
}

// ===============================================================================================
// 6. 시퀀스 상태머신 (non-blocking)
// ===============================================================================================
void startSequence(byte m) {
  switch (m) {
    case 1: seqT0 = comd10; seqT1 = comd11; break;
    case 2: seqT0 = comd20; seqT1 = comd21; break;
    case 3: seqT0 = comd30; seqT1 = comd31; break;
    case 4: seqT0 = comd40; seqT1 = comd41; break;
    default: return;
  }
  mode = m;
  seq_step = 0;
  seq_state = SEQ_EXEC;
}

void abortSequence(bool go_home) {
  Gmotor(GM_off);
  Gmotor(PM_off);
  seq_state = SEQ_IDLE;
  seq_step = 0;
  mode = 0;
  if (go_home) {
    ServoP0(WP0, 25);
    ServoP1(WP1, 25);
  }
  dxl.ledOff(ID_0);
  dxl.ledOff(ID_1);
}

void runSequence() {
  unsigned long now = millis();

  switch (seq_state) {
    case SEQ_EXEC: {
      float a = seqT0[seq_step];
      float b = seqT1[seq_step];
      if (a <= 0) {
        Gmotor(a == -1 ? GM_on : GM_off);
        seq_dur = (unsigned long)b;
        seq_t0 = now;
        seq_state = SEQ_WAIT_TOOL;
      } else {
        goal0 = constrain(a, 5, 355);
        goal1 = constrain(b, 10, 350);
        ServoP0(a, 25);
        ServoP1(b, 25);
        seq_t0 = now;
        seq_state = SEQ_WAIT_MOVE;
      }
      break;
    }
    case SEQ_WAIT_MOVE:
      if (now - seq_t0 >= SEQ_MOVE_MIN_MS) {
        if (servosArrived() || (now - seq_t0) >= SEQ_MOVE_TIMEOUT_MS) nextStep();
      }
      break;

    case SEQ_WAIT_TOOL:
      if (now - seq_t0 >= seq_dur) {
        Gmotor(GM_off);
        Gmotor(PM_on);
        seq_t0 = now;
        seq_state = SEQ_WAIT_PUMP;
      }
      break;

    case SEQ_WAIT_PUMP:
      if (now - seq_t0 >= SEQ_PUMP_MS) {
        Gmotor(PM_off);
        nextStep();
      }
      break;

    default:
      break;
  }
}

void nextStep() {
  if (seq_step >= SEQ_STEPS - 1) {
    abortSequence(true);           // 완료 → 원위치
  } else {
    seq_step++;
    seq_state = SEQ_EXEC;
  }
}

bool servosArrived() {
  float p0 = dxl.getPresentPosition(ID_0, UNIT_DEGREE);
  float p1 = dxl.getPresentPosition(ID_1, UNIT_DEGREE);
  return (fabs(p0 - goal0) < SEQ_POS_TOL_DEG) && (fabs(p1 - goal1) < SEQ_POS_TOL_DEG);
}

// ===============================================================================================
// 7. 센서 서브루틴
// ===============================================================================================
void initDualVL6180X() {
  pinMode(SHDN_LEFT, OUTPUT);
  pinMode(SHDN_RIGHT, OUTPUT);

  digitalWrite(SHDN_LEFT, LOW);
  digitalWrite(SHDN_RIGHT, LOW);
  delay(20);

  // 좌측만 켜고 0x29 → 0x30 변경
  digitalWrite(SHDN_LEFT, HIGH);
  delay(20);
  if (vl_left.begin()) {
    vl_left.setAddress(ADDR_VL_LEFT);
    is_vl_left_ok = true;
  }

  // 우측 켜기 (0x29 유지)
  digitalWrite(SHDN_RIGHT, HIGH);
  delay(20);
  if (vl_right.begin()) {
    is_vl_right_ok = true;
  }

  // 연속 측정 모드 (30ms 주기) → loop에서 블로킹 없이 결과만 회수
  unsigned long now = millis();
  if (is_vl_left_ok)  { vl_left.startRangeContinuous(30);  vl_left_last_ms  = now; }
  if (is_vl_right_ok) { vl_right.startRangeContinuous(30); vl_right_last_ms = now; }
}

// 새 측정값이 하나라도 들어오면 true
bool readVL6180X() {
  bool updated = false;
  unsigned long now = millis();

  if (is_vl_left_ok && vl_left.isRangeComplete()) {
    uint8_t st = vl_left.readRangeStatus();
    uint8_t r  = vl_left.readRangeResult();          // 인터럽트 클리어 포함
    dist_left  = (st == VL6180X_ERROR_NONE) ? r : 255;  // 255 = 측정범위 밖(장애물 없음)
    vl_left_last_ms = now;
    updated = true;
  }
  if (is_vl_right_ok && vl_right.isRangeComplete()) {
    uint8_t st = vl_right.readRangeStatus();
    uint8_t r  = vl_right.readRangeResult();
    dist_right = (st == VL6180X_ERROR_NONE) ? r : 255;
    vl_right_last_ms = now;
    updated = true;
  }

  // 고장 판정: 초기화 실패 또는 일정 시간 새 데이터 없음
  bool left_bad  = !is_vl_left_ok  || (now - vl_left_last_ms  > TOF_STALE_MS);
  bool right_bad = !is_vl_right_ok || (now - vl_right_last_ms > TOF_STALE_MS);
  if (left_bad)  dist_left  = 255;
  if (right_bad) dist_right = 255;
  tof_fault = left_bad || right_bad;

  return updated;
}

// 장애물 판정 (히스테리시스 + 연속 확인). 새 측정이 있을 때만 카운트
void updateObstacle(bool new_sample) {
  if (!new_sample) return;
  uint8_t d = min(dist_left, dist_right);

  if (!obstacle) {
    if (d < OBST_STOP_MM) {
      if (++obst_cnt >= OBST_CONFIRM_CNT) { obstacle = true; clear_cnt = 0; }
    } else {
      obst_cnt = 0;
    }
  } else {
    if (d > OBST_CLEAR_MM) {
      if (++clear_cnt >= OBST_CONFIRM_CNT) { obstacle = false; obst_cnt = 0; }
    } else {
      clear_cnt = 0;
    }
  }
}

bool initBMI160() {
  const uint8_t cand[2] = { 0x68, 0x69 };
  bool found = false;
  for (uint8_t i = 0; i < 2 && !found; i++) {
    Wire.beginTransmission(cand[i]);
    if (Wire.endTransmission() == 0) {
      bmi160_addr = cand[i];
      found = true;
    }
  }
  if (!found) return false;

  // CHIP ID 확인 (0xD1)
  Wire.beginTransmission(bmi160_addr);
  Wire.write(BMI160_CHIP_ID_REG);
  Wire.endTransmission(false);
  Wire.requestFrom(bmi160_addr, (uint8_t)1);
  if (!Wire.available() || Wire.read() != BMI160_CHIP_ID) return false;

  Wire.beginTransmission(bmi160_addr);
  Wire.write(BMI160_CMD_REG);
  Wire.write(0x11);                  // ACC normal mode
  Wire.endTransmission();
  delay(10);

  Wire.beginTransmission(bmi160_addr);
  Wire.write(BMI160_CMD_REG);
  Wire.write(0x15);                  // GYR normal mode
  Wire.endTransmission();
  delay(60);

  return true;
}

void readBMI160() {
  Wire.beginTransmission(bmi160_addr);
  Wire.write(BMI160_DATA_REG);
  if (Wire.endTransmission(false) != 0) return;

  Wire.requestFrom(bmi160_addr, (uint8_t)12);
  if (Wire.available() >= 12) {
    uint8_t b[12];
    for (int i = 0; i < 12; i++) b[i] = Wire.read();

    raw_gx = (int16_t)((b[1]  << 8) | b[0]);
    raw_gy = (int16_t)((b[3]  << 8) | b[2]);
    raw_gz = (int16_t)((b[5]  << 8) | b[4]);
    raw_ax = (int16_t)((b[7]  << 8) | b[6]);
    raw_ay = (int16_t)((b[9]  << 8) | b[8]);
    raw_az = (int16_t)((b[11] << 8) | b[10]);

    ax = raw_ax / 16384.0f;
    ay = raw_ay / 16384.0f;
    az = raw_az / 16384.0f;
    gx = raw_gx / 16.4f;
    gy = raw_gy / 16.4f;
    gz = raw_gz / 16.4f;
  }
}

// ===============================================================================================
// 8. RC 입력
// ===============================================================================================
void GetvalCH() {
  uint16_t c[PPM_CH_NUM + 1];
  unsigned long last;
  noInterrupts();
  for (int i = 0; i <= PPM_CH_NUM; i++) c[i] = ppm_ch[i];
  last = ppm_last_frame_us;
  interrupts();

  valueCH1 = c[1]; valueCH2 = c[2]; valueCH3 = c[3]; valueCH4 = c[4];
  valueCH5 = c[5]; valueCH6 = c[6]; valueCH7 = c[7]; valueCH8 = c[8];

  bool link_alive = (last != 0) && ((micros() - last) < PPM_TIMEOUT_US);
  Ocu = (link_alive && valueCH7 > 1100 && valueCH7 < 1900) ? 1 : 0;

  avgCH1 = avgCH1 * 0.5 + valueCH1 * 0.5;
  avgCH2 = avgCH2 * 0.5 + valueCH2 * 0.5;
  avgCH3 = avgCH3 * 0.5 + valueCH3 * 0.5;
  avgCH4 = avgCH4 * 0.5 + valueCH4 * 0.5;
  avgCH5 = avgCH5 * 0.8 + valueCH5 * 0.2;
  avgCH6 = avgCH6 * 0.8 + valueCH6 * 0.2;
  avgCH7 = avgCH7 * 0.8 + valueCH7 * 0.2;
  avgCH8 = avgCH8 * 0.8 + valueCH8 * 0.2;

  fvCH3 = map(int(avgCH3), 1000, 2000, -400, 400);
  if (fvCH3 <= -DZ3)     fvCH3 += DZ3;
  else if (DZ3 <= fvCH3) fvCH3 -= DZ3;
  else                   fvCH3 = 0;

  fvCH4 = map(int(avgCH4), 1000, 2000, -400, 400);
  if (fvCH4 <= -DZ4)     fvCH4 += DZ4;
  else if (DZ4 <= fvCH4) fvCH4 -= DZ4;
  else                   fvCH4 = 0;
}

// ===============================================================================================
// 9. 액추에이터 / 통신
// ===============================================================================================
void ServoP0(float setP, int speed) {
  speed = constrain(speed, 1, 50);   // 0 = 무제한 속도이므로 최소 1
  setP  = constrain(setP, 5, 355);
  dxl.ledOn(ID_0);
  dxl.writeControlTableItem(PROFILE_VELOCITY, ID_0, speed);
  dxl.setGoalPosition(ID_0, setP, UNIT_DEGREE);
}

void ServoP1(float setP, int speed) {
  speed = constrain(speed, 1, 20);
  setP  = constrain(setP, 10, 350);
  dxl.ledOn(ID_1);
  dxl.writeControlTableItem(PROFILE_VELOCITY, ID_1, speed);
  dxl.setGoalPosition(ID_1, setP, UNIT_DEGREE);
}

void Gmotor(int m) {
  if (m == GM_off) digitalWrite(GRIND_PIN, LOW);
  if (m == GM_on)  digitalWrite(GRIND_PIN, HIGH);
  if (m == PM_off) digitalWrite(PUMP_PIN, LOW);
  if (m == PM_on)  digitalWrite(PUMP_PIN, HIGH);
}

// 패킷: =,adc0,adc1,adc2,adc3,adc4,adc5,adc6,gz,dist_left,dist_right,flags
//   (OpenRB-150 아날로그 입력은 A0~A6, A7 없음)
//   flags: bit0 = 장애물 전진차단, bit1 = ToF 고장, bit2 = RC 수신 정상
void HC12() {
  int flags = (obstacle ? 1 : 0) | (tof_fault ? 2 : 0) | (Ocu ? 4 : 0);
  char buf[96];
  snprintf(buf, sizeof(buf), "=,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%d",
           analogRead(A0), analogRead(A1), analogRead(A2), analogRead(A3),
           analogRead(A4), analogRead(A5), analogRead(A6),
           (int)gz, (unsigned)dist_left, (unsigned)dist_right, flags);
  HC12_SERIAL.println(buf);
}
