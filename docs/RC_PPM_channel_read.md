# RC PPM 채널 읽기 (Radiolink R8FM → OpenRB-150)

벽면로버의 무선 조종 입력은 Radiolink 송신기와 R8FM 수신기를 PPM 모드로 사용하며,
OpenRB-150의 **Pin 6** 한 개로 8채널을 모두 읽습니다.

## 1. 배선

| R8FM | OpenRB-150 | 비고 |
|------|------------|------|
| PPM 신호 | Pin 6 | PA20, EXTINT4. `INPUT_PULLUP` |
| + | 5V | 수신기 전원 |
| − | GND | 공통 접지 |

## 2. PPM 프레임과 타이밍

- 인터럽트: Pin 6 **FALLING** 엣지마다 `micros()`를 읽고, 직전 엣지와의 간격을 계산합니다.
- 채널 값: 엣지 간격 그대로 사용, 보통 **1000 ~ 2000 us** (중립 1500 us).
- Sync(프레임 시작): 간격이 **4000 us 초과**이면 Sync로 판정합니다.
- 채널 순서: Sync 다음 간격이 **CH1**, 그 뒤로 CH2 … **CH8**.

```
 ... | Sync(>4ms) | CH1 | CH2 | CH3 | CH4 | CH5 | CH6 | CH7 | CH8 | Sync | ...
```

## 3. 시험용 스케치 (RC_ppmchannel_read03)

수신기 신호만 확인하는 최소 코드입니다. 저장소의
[`examples/RC_ppmchannel_read03`](../examples/RC_ppmchannel_read03/RC_ppmchannel_read03.ino)에 같은 코드가 있습니다.
시리얼 모니터 9600bps로 CH1~CH8 값이 탭으로 구분되어 50ms마다 출력됩니다.

```cpp
// this code reads value from RC reciever(radiolink R8FM ) from PPM pin (Pin 6 ) & 8ch
// Robotis  OpenRB-150 con
unsigned long int a,b,c;
int ch[10];
int  n=0;

void setup() {
  Serial.begin(9600);
  pinMode(6, INPUT_PULLUP);
  // enabling interrupt at pin 6 = PPM
  attachInterrupt(digitalPinToInterrupt(6), read_me,  FALLING);
  delay(200);
}

void loop() {
  Serial.print(ch[1]);Serial.print("\t");
  Serial.print(ch[2]);Serial.print("\t");
  Serial.print(ch[3]);Serial.print("\t");
  Serial.print(ch[4]); Serial.print("\t");
  Serial.print(ch[5]); Serial.print("\t");
  Serial.print(ch[6]); Serial.print("\t");
  Serial.print(ch[7]); Serial.print("\t");
  Serial.print(ch[8]); Serial.println(" ");
  delay(50);
}

void  read_me()  {   //store time value  when pin signal falling
  a = micros();
  c = a-b;           // calculating  time between two peaks, values  1000 ~2000
  b = a;             // store old-micros
  if( c > 4000 ){ n = 0; }    //   find start
  ch[n] = c;                  //   storing 9 value in  array
  n = (n+1)%9;                //    0~8 iter 반복
}
```

`ch[0]`에는 Sync 간격이 들어가고, `ch[1]`~`ch[8]`이 CH1~CH8입니다.

## 4. 통합 제어 스케치(OpenRB150_Full_Control)의 구현

`OpenRB150_Full_Control/OpenRB150_Full_Control.ino`의 `read_me()`는 시험용 스케치와
**같은 채널 매핑과 Sync 기준(4000 us)**을 쓰며, 다음 안전 장치를 더했습니다.

| 항목 | 값 | 설명 |
|------|----|------|
| `PPM_PIN` | 6 | FALLING 인터럽트 |
| `PPM_CH_NUM` | 8 | CH1~CH8, `ppm_ch[1..8]` |
| `PPM_SYNC_US` | 4000 | 이보다 긴 간격은 Sync, 다음 간격이 CH1 |
| 유효 펄스 범위 | 800 ~ 2200 us | 범위 밖 펄스는 버리고 이전 값 유지 |
| 채널 인덱스 | Sync 후 8개만 저장 | 다음 Sync 전 추가 펄스는 무시 (배열 넘침 방지) |
| `PPM_TIMEOUT_US` | 100 ms | Sync가 이 시간 동안 없으면 수신 끊김 → Failsafe |
| ISR 공유 변수 | `volatile` + `noInterrupts()` 복사 | `GetvalCH()`에서 한 번에 스냅샷 |

### 채널 용도

> 2026-12-09 변경: 전후진 주행 CH2 → CH3, 조종 허용 CH6 → CH7. 기존 CH7의 시퀀스 세트 선택은 CH6으로 옮겼습니다.

| 채널 | 용도 | 처리 |
|------|------|------|
| CH1 | (미사용, 텔레메트리 확장용) | 평균 0.5 |
| CH2 | (미사용) | 평균 0.5 |
| CH3 | 주행 전진/후진 | 평균 0.5 → `fvCH3` −400~400, 데드존 ±10 → 주행 ESC (Pin 4) |
| CH4 | 조향 | 평균 0.5 → `fvCH4` −400~400, 데드존 ±10 → 조향 ESC (Pin 5) |
| CH5 | 로봇팔 시퀀스 스위치 | <1300: 시퀀스 1/2, >1700: 시퀀스 3/4, 중립: 중단 후 원위치 |
| CH6 | 시퀀스 세트 선택 | <1500: 시퀀스 1/3, ≥1500: 시퀀스 2/4 |
| CH7 | 조종 허용 (Ocu) | 1100~1900 us이고 수신 정상일 때만 동작, 아니면 전 출력 정지 |
| CH8 | (미사용) | 평균 0.8 |

## 5. 확인 절차

1. `examples/RC_ppmchannel_read03` 업로드 → 시리얼 모니터 9600bps.
2. 송신기 스틱/스위치를 움직여 CH1~CH8 값이 1000~2000 us 사이에서 바뀌는지, 채널 순서가 위 표와 같은지 확인.
3. 송신기를 끄면 시험용 스케치는 마지막 값을 유지합니다. 통합 스케치는 100 ms 후 Ocu=0(정지)이 되는지 HC-12 텔레메트리 flags bit2로 확인합니다.
