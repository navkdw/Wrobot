/*************************************************************************************************
 * 다이나믹셀 시퀀스 단독 테스트 스케치 (OpenRB-150)
 *
 * OpenRB150_Full_Control.ino 에서 다이나믹셀 시퀀스 부분만 분리했습니다.
 *   - 다이나믹셀: Serial1 (TTL), ID 0 / ID 1, Protocol 2.0, 57600bps
 *   - 시퀀스 테이블 comd10~41 (16단계 x 4모드) 와 non-blocking 상태머신은 원본과 동일
 *   - RC 수신기 대신 USB 시리얼 명령으로 조작 (조종기 없이 테스트 가능)
 *
 * 제외한 것: PPM 수신, ESC 주행, VL6180X, BMI160, HC-12
 *
 * 안전 기본값
 *   - 그라인더(Pin 2)·펌프(Pin 3)는 TOOLS_ENABLE 0 (드라이런): 도구 단계는 시간만 기다리고
 *     출력은 LOW 유지, 시리얼에 로그만 남깁니다. 실제 구동은 't' 명령 또는 TOOLS_ENABLE 1.
 *
 * 시리얼 명령 (115200bps, 줄바꿈 설정 무관)
 *   1~4 : 해당 모드 시퀀스 시작
 *   s   : 시퀀스 중단 + 원위치(WP0, WP1)
 *   h   : 원위치로 이동 (시퀀스 대기 중일 때)
 *   n   : 스텝 모드 토글 (켜면 단계마다 'g' 입력을 기다림)
 *   g   : 스텝 모드에서 다음 단계 진행
 *   t   : 도구(그라인더/펌프) 실제 출력 토글
 *   p   : 현재 위치/상태 출력
 *   ?   : 도움말
 *************************************************************************************************/

#include <Arduino.h>
#include <Dynamixel2Arduino.h>

// ---------------- 핀 / 다이나믹셀 ----------------
#define GRIND_PIN         2
#define PUMP_PIN          3

#define DXL_SERIAL        Serial1
const int   DXL_DIR_PIN          = -1;
const float DXL_PROTOCOL_VERSION = 2.0;
#define DXL_BAUD          57600

#define ID_0              0
#define ID_1              1
#define WP0               258
#define WP1               90

// ---------------- 설정 ----------------
#define TOOLS_ENABLE        0      // 0: 드라이런(도구 출력 안 함), 1: 실제 구동
#define SEQ_SPEED           25     // 시퀀스 중 프로파일 속도 (ServoP0/1 에서 각각 제한됨)
#define SEQ_STEPS           16
#define SEQ_POS_TOL_DEG     3.0f
#define SEQ_MOVE_MIN_MS     60
#define SEQ_MOVE_TIMEOUT_MS 12000
#define SEQ_PUMP_MS         100
#define LOOP_PERIOD_MS      20

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

// ---------------- 시퀀스 테이블 (원본과 동일) ----------------
//   comdX0 > 0   : 서보 이동 (ID0 각도, ID1 각도)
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

// ---------------- 상태 ----------------
enum SeqState { SEQ_IDLE, SEQ_EXEC, SEQ_WAIT_MOVE, SEQ_WAIT_TOOL, SEQ_WAIT_PUMP, SEQ_WAIT_STEP };
SeqState      seq_state = SEQ_IDLE;
const float*  seqT0 = nullptr;
const float*  seqT1 = nullptr;
byte          mode = 0;
byte          seq_step = 0;
unsigned long seq_t0 = 0, seq_dur = 0, step_start_ms = 0, seq_start_ms = 0;
float goal0 = WP0, goal1 = WP1;

bool tools_enabled = TOOLS_ENABLE;
bool step_mode = false;
bool dxl_ok0 = false, dxl_ok1 = false;
unsigned long loop_timer = 0;

// ---------------- 액추에이터 ----------------
void ServoP0(float setP, int speed) {
  speed = constrain(speed, 1, 50);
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

void grinder(bool on) {
  digitalWrite(GRIND_PIN, (on && tools_enabled) ? HIGH : LOW);
  if (on) Serial.println(tools_enabled ? F("    grinder ON") : F("    grinder ON (dry-run)"));
}

void pump(bool on) {
  digitalWrite(PUMP_PIN, (on && tools_enabled) ? HIGH : LOW);
  if (on) Serial.println(tools_enabled ? F("    pump ON 100ms") : F("    pump ON 100ms (dry-run)"));
}

void toolsOff() {
  digitalWrite(GRIND_PIN, LOW);
  digitalWrite(PUMP_PIN, LOW);
}

// ---------------- 시퀀스 ----------------
bool servosArrived() {
  float p0 = dxl.getPresentPosition(ID_0, UNIT_DEGREE);
  float p1 = dxl.getPresentPosition(ID_1, UNIT_DEGREE);
  return (fabs(p0 - goal0) < SEQ_POS_TOL_DEG) && (fabs(p1 - goal1) < SEQ_POS_TOL_DEG);
}

void goHome() {
  goal0 = WP0; goal1 = WP1;
  ServoP0(WP0, SEQ_SPEED);
  ServoP1(WP1, SEQ_SPEED);
}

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
  seq_start_ms = millis();
  seq_state = step_mode ? SEQ_WAIT_STEP : SEQ_EXEC;
  Serial.print(F("== Sequence mode ")); Serial.print(m);
  Serial.println(tools_enabled ? F(" start (tools LIVE)") : F(" start (tools dry-run)"));
  if (step_mode) Serial.println(F("   step mode: send 'g' for next step"));
}

void abortSequence(bool go_home, const __FlashStringHelper* why) {
  toolsOff();
  seq_state = SEQ_IDLE;
  seq_step = 0;
  mode = 0;
  if (go_home) goHome();
  dxl.ledOff(ID_0);
  dxl.ledOff(ID_1);
  Serial.print(F("== Sequence end: ")); Serial.println(why);
}

void nextStep() {
  Serial.print(F("    done in ")); Serial.print(millis() - step_start_ms); Serial.println(F(" ms"));
  if (seq_step >= SEQ_STEPS - 1) {
    Serial.print(F("   total ")); Serial.print((millis() - seq_start_ms) / 1000.0f, 1); Serial.println(F(" s"));
    abortSequence(true, F("complete, returning home"));
  } else {
    seq_step++;
    seq_state = step_mode ? SEQ_WAIT_STEP : SEQ_EXEC;
  }
}

void runSequence() {
  unsigned long now = millis();

  switch (seq_state) {
    case SEQ_EXEC: {
      float a = seqT0[seq_step];
      float b = seqT1[seq_step];
      step_start_ms = now;
      Serial.print(F("  step ")); Serial.print(seq_step); Serial.print(F(": "));
      if (a <= 0) {
        Serial.print(a == -1 ? F("TOOL grind ") : F("TOOL wait "));
        Serial.print((unsigned long)b); Serial.println(F(" ms + pump"));
        grinder(a == -1);
        seq_dur = (unsigned long)b;
        seq_t0 = now;
        seq_state = SEQ_WAIT_TOOL;
      } else {
        goal0 = constrain(a, 5, 355);
        goal1 = constrain(b, 10, 350);
        Serial.print(F("MOVE ID0 ")); Serial.print(goal0, 0);
        Serial.print(F(" / ID1 ")); Serial.println(goal1, 0);
        ServoP0(a, SEQ_SPEED);
        ServoP1(b, SEQ_SPEED);
        seq_t0 = now;
        seq_state = SEQ_WAIT_MOVE;
      }
      break;
    }
    case SEQ_WAIT_MOVE:
      if (now - seq_t0 >= SEQ_MOVE_MIN_MS) {
        if (servosArrived()) {
          nextStep();
        } else if (now - seq_t0 >= SEQ_MOVE_TIMEOUT_MS) {
          Serial.print(F("    TIMEOUT pos0=")); Serial.print(dxl.getPresentPosition(ID_0, UNIT_DEGREE), 1);
          Serial.print(F(" pos1="));            Serial.println(dxl.getPresentPosition(ID_1, UNIT_DEGREE), 1);
          nextStep();
        }
      }
      break;

    case SEQ_WAIT_TOOL:
      if (now - seq_t0 >= seq_dur) {
        grinder(false);
        pump(true);
        seq_t0 = now;
        seq_state = SEQ_WAIT_PUMP;
      }
      break;

    case SEQ_WAIT_PUMP:
      if (now - seq_t0 >= SEQ_PUMP_MS) {
        pump(false);
        nextStep();
      }
      break;

    default:   // SEQ_IDLE, SEQ_WAIT_STEP
      break;
  }
}

// ---------------- 시리얼 명령 ----------------
void printStatus() {
  Serial.print(F("ID0 ")); Serial.print(dxl_ok0 ? F("OK ") : F("NO RESPONSE "));
  Serial.print(dxl.getPresentPosition(ID_0, UNIT_DEGREE), 1);
  Serial.print(F(" deg | ID1 ")); Serial.print(dxl_ok1 ? F("OK ") : F("NO RESPONSE "));
  Serial.print(dxl.getPresentPosition(ID_1, UNIT_DEGREE), 1);
  Serial.print(F(" deg | mode ")); Serial.print(mode);
  Serial.print(F(" step ")); Serial.print(seq_step);
  Serial.print(F(" | tools ")); Serial.print(tools_enabled ? F("LIVE") : F("dry-run"));
  Serial.print(F(" | step mode ")); Serial.println(step_mode ? F("on") : F("off"));
}

void printHelp() {
  Serial.println(F("Commands: 1-4 start | s stop+home | h home | n step mode | g next | t tools | p status | ? help"));
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case '1': case '2': case '3': case '4':
        if (seq_state == SEQ_IDLE) startSequence(c - '0');
        else Serial.println(F("busy: send 's' to stop first"));
        break;
      case 's': case 'S':
        if (seq_state != SEQ_IDLE) abortSequence(true, F("stopped by user"));
        else { toolsOff(); goHome(); Serial.println(F("idle: home")); }
        break;
      case 'h': case 'H':
        if (seq_state == SEQ_IDLE) { goHome(); Serial.println(F("home")); }
        else Serial.println(F("busy: send 's' to stop first"));
        break;
      case 'n': case 'N':
        step_mode = !step_mode;
        Serial.print(F("step mode ")); Serial.println(step_mode ? F("on") : F("off"));
        if (!step_mode && seq_state == SEQ_WAIT_STEP) seq_state = SEQ_EXEC;
        break;
      case 'g': case 'G':
        if (seq_state == SEQ_WAIT_STEP) seq_state = SEQ_EXEC;
        break;
      case 't': case 'T':
        tools_enabled = !tools_enabled;
        if (!tools_enabled) toolsOff();
        Serial.print(F("tools ")); Serial.println(tools_enabled ? F("LIVE - grinder/pump will run") : F("dry-run"));
        break;
      case 'p': case 'P': printStatus(); break;
      case '?':           printHelp();   break;
      default: break;     // 줄바꿈 등 무시
    }
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  unsigned long t = millis();
  while (!Serial && millis() - t < 3000) { }   // USB 시리얼 연결 대기 (최대 3초)

  pinMode(GRIND_PIN, OUTPUT);
  pinMode(PUMP_PIN, OUTPUT);
  toolsOff();

  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(DXL_PROTOCOL_VERSION);

  dxl_ok0 = dxl.ping(ID_0);
  dxl_ok1 = dxl.ping(ID_1);
  Serial.println(F("DXL sequence test"));
  Serial.print(F("ping ID0: ")); Serial.println(dxl_ok0 ? F("OK") : F("FAIL"));
  Serial.print(F("ping ID1: ")); Serial.println(dxl_ok1 ? F("OK") : F("FAIL"));
  if (!dxl_ok0 || !dxl_ok1) {
    Serial.println(F("check: power(12V), ID, baud 57600, protocol 2.0, TTL cable"));
  }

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

  goal0 = WP0; goal1 = WP1;
  ServoP0(WP0, 20);
  ServoP1(WP1, 20);

  Serial.println(tools_enabled ? F("tools: LIVE") : F("tools: dry-run (send 't' to enable)"));
  printHelp();
}

void loop() {
  handleSerial();

  if ((millis() - loop_timer) < LOOP_PERIOD_MS) return;
  loop_timer = millis();

  runSequence();
}
