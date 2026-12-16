# crsf_telemetry_pc.py: 조종기 USB 로 CRSF 텔레메트리 받기 (PC 용 파이썬 샘플)

로버가 보낸 GPS 텔레메트리를 조종기(EdgeTX)의 USB 시리얼로 PC 에서 받아 화면에 출력하고 CSV 로 기록합니다.

```
로버(OpenRB-150) → CRSF 수신기 ~~무선~~ 송신 모듈(ELRS/Crossfire) → 조종기(EdgeTX) → USB(VCP) → PC
```

## 1. 조종기(EdgeTX) 설정

1. **SYS → HARDWARE → Serial port** 에서 `USB-VCP` 항목을 **Telemetry Mirror** 로 설정합니다.
   조종기가 송신 모듈에서 받은 CRSF 텔레메트리 프레임을 그대로 USB 시리얼로 복사합니다.
2. USB 케이블을 연결하면 나오는 선택 창에서 **USB Serial (VCP)** 를 고릅니다.
   (SYS → RADIO SETUP → USB Mode 를 `Serial` 로 고정해도 됩니다.)
   이 모드에서는 조이스틱/저장장치로 동작하지 않습니다.
3. 조종기 TELEMETRY 화면에서 GPS 값이 보이는 상태(로버 스케치 README 6장)면 PC 에서도 같은 값이 들어옵니다.

- PC 에서는 VID `0483`, PID `5740` 가상 COM 포트(Windows `COMx`, Linux `/dev/ttyACM0`, macOS `/dev/cu.usbmodem…`)로 보입니다.
- VCP 는 가상 포트라 보레이트 값은 실제 속도에 영향이 없습니다.
- EdgeTX 버전에 따라 메뉴 이름이 조금 다를 수 있습니다. 실제 조종기로는 아직 확인하지 않았습니다.

## 2. 설치 / 실행

```sh
pip install pyserial
python crsf_telemetry_pc.py --list                    # 포트 목록 (EdgeTX 는 "<- EdgeTX?" 표시)
python crsf_telemetry_pc.py                           # EdgeTX 포트 자동 탐색
python crsf_telemetry_pc.py --port COM5 --csv gps_log.csv
python crsf_telemetry_pc.py --raw                     # 해석하지 않는 프레임도 16진수 출력
```

출력 예:

```
08:22:14 LQ 100% RSSI  -60dBm SNR  -5 | DL LQ  99% RSSI  -70dBm | GPS 37.5665000,126.9780000 alt 50m spd 3.8km/h hdg 90.0 sat 12 (0.2s ago)  [frames 2, crcErr 0]
```

CSV 열: `pc_time, lat, lon, alt_m, speed_kmh, heading_deg, sats, lq, rssi_dbm, snr` (GPS 프레임을 받을 때마다 한 줄).

## 3. 해석하는 프레임

| 타입 | 내용 | 비고 |
|---|---|---|
| 0x02 GPS | 위도/경도(1e-7도), 속도(km/h), 방향(도), 고도(m), 위성 수 | 로버 스케치가 보내는 값 |
| 0x14 Link statistics | 업/다운링크 RSSI, LQ, SNR, 송신 출력 | 송신 모듈이 만들어 보냄 |
| 0x08 Battery | 전압, 전류, 사용 용량, 잔량 | 나중에 로버 배터리 송신 시 사용 |
| 0x1E Attitude | 롤/피치/요(도) | 나중에 IMU 자세 송신 시 사용 |
| 0x09 Baro altitude, 0x07 Vario, 0x21 Flight mode | | |

`CrsfParser` 와 `apply_frame()` 은 시리얼과 분리되어 있어 다른 프로그램(지상국 GUI, 경로 계획 등)에 그대로 가져다 쓸 수 있습니다.

## 4. 검증

- 로버 스케치(`CrsfLite`)가 만든 GPS 프레임 바이트와 링크/배터리/자세/모드 프레임을 7바이트씩 쪼개 넣고,
  앞쪽 쓰레기 바이트와 CRC 오류 프레임을 섞어 해석 결과를 확인했습니다.
- 가상 시리얼(pty)로 pyserial 을 통해 실제 수신 경로와 CSV 기록을 확인했습니다.
- **실제 조종기 연결 시험은 하지 않았습니다.**
