/*************************************************************************************************
 * 벽면로버 주행 테스트 스케치 (OpenRB-150)
 *
 * OpenRB150_Full_Control.ino 에서 "주행" 기능만 분리한 1단계 시험용 스케치입니다.
 * 센서(BMI160, VL6180X), 다이나믹셀 로봇팔, 그라인더/펌프, HC-12 는 포함하지 않습니다.
 *
 *  - Radiolink R8FM PPM 입력 : Pin 6 (외부 인터럽트, FALLING)
 *  - 2-WAY ESC 주행          : Pin 4 (CH2)
 *  - 2-WAY ESC 조향          : Pin 5 (CH4)
 *  - 페일세이프              : PPM 프레임 100ms 끊김 또는 CH6 스위치 범위 밖 → 즉시 중립 + 디스암
 *  - 아밍                    : 링크 정상 + CH6 ON + 스틱(CH2/CH4) 중립을 3초 연속 유지해야 출력 허용
 *  - 출력 제한               : DRIVE_LIMIT (기본 30%) 로 ESC 출력 폭 제한
 *  - 시리얼 모니터(115200)   : 채널값/상태/출력 펄스를 100ms 주기로 출력
 *************************************************************************************************/

#include <Arduino.h>
#include <Servo.h>

// ===============================================================================================
// 1. 핀 / 파라미터
// ===============================================================================================
#define ESC_DRIVE_PIN     4
#define ESC_STEER_PIN     5
#define PPM_PIN           6

// PPM
#define PPM_CH_NUM        8
#define PPM_SYNC_US       4000      // 이보다 긴 간격 = 프레임 시작(Sync)
#define PPM_TIMEOUT_US    100000UL  // 100ms 동안 프레임 없으면 수신 끊김 판정

// 채널 할당 (Full_Control 과 동일)
#define CH_DRIVE          2         // 주행 (스로틀/엘리베이터 스틱)
#define CH_STEER          4         // 조향 (러더 스틱)
#define CH_ENABLE         6         // 활성 스위치: 1100~1900us 범위일 때만 동작

// 출력
#define ESC_NEUTRAL_US    1500
#define ESC_SPAN_US       500       // 100% 출력 시 중립 대비 ±500us (1000~2000us)
#define DRIVE_LIMIT       30        // 주행 최대 출력 [%]
#define STEER_LIMIT       30        // 조향 최대 출력 [%]
#define DRIVE_REVERSE     0         // 1 이면 주행 방향 반전
#define STEER_REVERSE     0         // 1 이면 조향 방향 반전

// 입력 처리
#define STICK_DEADBAND    10        // 스틱 중립 데드밴드 (-400~400 스케일 기준)
#define ARM_NEUTRAL_BAND  30        // 아밍 시 스틱 중립 판정 허용폭 (-400~400 스케일)
#define ARM_HOLD_MS       3000      // 아밍 대기 시간

// 루프
#define LOOP_PERIOD_MS    20        // 50Hz
#define PRINT_PERIOD_MS   100

// ===============================================================================================
// 2. 전역 변수
// ===============================================================================================
Servo escDrive;
Servo escSteer;

// PPM (ISR 공유)
volatile uint16_t      ppm_ch[PPM_CH_NUM + 1] = { 0, 1500, 1500, 1500, 1500, 0, 0, 1500, 1500 };
volatile uint8_t       ppm_idx = PPM_CH_NUM + 1;
volatile unsigned long ppm_last_frame_us = 0;

uint16_t ch[PPM_CH_NUM + 1];
float    avgDrive = 1500, avgSteer = 1500;
int      cmdDrive = 0, cmdSteer = 0;     // -400 ~ 400
int      outDriveUs = ESC_NEUTRAL_US, outSteerUs = ESC_NEUTRAL_US;

bool link_ok   = false;   // PPM 프레임 수신 중
bool enable_ok = false;   // CH6 스위치 정상
bool armed     = false;
unsigned long arm_start_ms = 0;

unsigned long loop_timer  = 0;
unsigned long print_timer = 0;

// ===============================================================================================
// 3. PPM ISR
// ===============================================================================================
void ppmISR() {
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
// 4. 유틸
// ===============================================================================================
// 1000~2000us → -400~400, 데드밴드 적용
int stickToCmd(float us) {
  int v = map((int)us, 1000, 2000, -400, 400);
  if (v <= -STICK_DEADBAND)      v += STICK_DEADBAND;
  else if (v >= STICK_DEADBAND)  v -= STICK_DEADBAND;
  else                           v = 0;
  return constrain(v, -400, 400);
}

// -400~400 명령 → ESC 펄스(us), 출력 제한 적용
int cmdToUs(int cmd, int limit_pct, bool reverse) {
  if (reverse) cmd = -cmd;
  long span = (long)ESC_SPAN_US * limit_pct / 100;
  return ESC_NEUTRAL_US + (int)((long)cmd * span / 400);
}

void outputNeutral() {
  outDriveUs = ESC_NEUTRAL_US;
  outSteerUs = ESC_NEUTRAL_US;
  escDrive.writeMicroseconds(outDriveUs);
  escSteer.writeMicroseconds(outSteerUs);
}

// ===============================================================================================
// 5. RC 입력 / 상태 갱신
// ===============================================================================================
void readRC() {
  unsigned long last;
  noInterrupts();
  for (int i = 0; i <= PPM_CH_NUM; i++) ch[i] = ppm_ch[i];
  last = ppm_last_frame_us;
  interrupts();

  link_ok   = (last != 0) && ((micros() - last) < PPM_TIMEOUT_US);
  enable_ok = (ch[CH_ENABLE] > 1100 && ch[CH_ENABLE] < 1900);

  avgDrive = avgDrive * 0.5f + ch[CH_DRIVE] * 0.5f;
  avgSteer = avgSteer * 0.5f + ch[CH_STEER] * 0.5f;
  cmdDrive = stickToCmd(avgDrive);
  cmdSteer = stickToCmd(avgSteer);
}

void updateArming() {
  unsigned long now = millis();

  if (!link_ok || !enable_ok) {         // 페일세이프: 즉시 디스암
    armed = false;
    arm_start_ms = 0;
    return;
  }
  if (armed) return;

  bool sticks_neutral = (abs(cmdDrive) <= ARM_NEUTRAL_BAND) && (abs(cmdSteer) <= ARM_NEUTRAL_BAND);
  if (!sticks_neutral) {                // 스틱이 움직이면 카운트 재시작
    arm_start_ms = 0;
    return;
  }
  if (arm_start_ms == 0) {
    arm_start_ms = now;
    Serial.println(F("[ARM] 스틱 중립 유지 중... 3초 후 아밍"));
  } else if (now - arm_start_ms >= ARM_HOLD_MS) {
    armed = true;
    Serial.println(F("[ARM] ARMED - 주행 출력 허용"));
  }
}

// ===============================================================================================
// 6. setup / loop
// ===============================================================================================
void setup() {
  Serial.begin(115200);

  // ESC 는 가장 먼저 중립으로 (부팅 중 오동작 방지)
  escDrive.attach(ESC_DRIVE_PIN);
  escSteer.attach(ESC_STEER_PIN);
  outputNeutral();

  pinMode(PPM_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PPM_PIN), ppmISR, FALLING);

  delay(200);
  Serial.println(F("OpenRB150_Drive_Test start"));
  Serial.print(F("DRIVE_LIMIT=")); Serial.print(DRIVE_LIMIT);
  Serial.print(F("%  STEER_LIMIT=")); Serial.print(STEER_LIMIT); Serial.println('%');
}

void loop() {
  unsigned long now = millis();
  if (now - loop_timer < LOOP_PERIOD_MS) return;
  loop_timer = now;

  readRC();
  bool was_armed = armed;
  updateArming();
  if (was_armed && !armed) {
    Serial.println(link_ok ? F("[FAILSAFE] CH6 스위치 OFF - 디스암")
                           : F("[FAILSAFE] PPM 수신 끊김 - 디스암"));
  }

  if (armed) {
    outDriveUs = cmdToUs(cmdDrive, DRIVE_LIMIT, DRIVE_REVERSE);
    outSteerUs = cmdToUs(cmdSteer, STEER_LIMIT, STEER_REVERSE);
    escDrive.writeMicroseconds(outDriveUs);
    escSteer.writeMicroseconds(outSteerUs);
  } else {
    outputNeutral();
  }

  if (now - print_timer >= PRINT_PERIOD_MS) {
    print_timer = now;
    char buf[128];
    snprintf(buf, sizeof(buf),
             "CH1-8 %4u %4u %4u %4u %4u %4u %4u %4u | link=%d en=%d arm=%d | cmd D=%4d S=%4d | out D=%4d S=%4d",
             ch[1], ch[2], ch[3], ch[4], ch[5], ch[6], ch[7], ch[8],
             link_ok, enable_ok, armed, cmdDrive, cmdSteer, outDriveUs, outSteerUs);
    Serial.println(buf);
  }
}
