#!/usr/bin/env python3
"""
송신기(EdgeTX 조종기) USB 로 들어오는 CRSF 텔레메트리를 PC 에서 받아 출력/기록하는 샘플.

경로: 로버(OpenRB-150) → CRSF 수신기 → 무선 → 송신 모듈(ELRS/Crossfire) → 조종기
      → 조종기 USB 시리얼(VCP, "Telemetry Mirror") → PC (이 스크립트)

필요 패키지: pyserial  (pip install pyserial)

사용 예:
  python crsf_telemetry_pc.py --list                 # 시리얼 포트 목록
  python crsf_telemetry_pc.py                        # EdgeTX 포트 자동 탐색
  python crsf_telemetry_pc.py --port COM5            # Windows
  python crsf_telemetry_pc.py --port /dev/ttyACM0 --csv gps_log.csv
  python crsf_telemetry_pc.py --raw                  # 알 수 없는 프레임도 16진수로 출력
"""

import argparse
import csv
import struct
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterator, Optional, Tuple

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None

# ------------------------------------------------------------------------------------------------
# CRSF 상수
# ------------------------------------------------------------------------------------------------
SYNC_BYTES = {0xC8, 0xEA, 0xEC, 0xEE}   # FC, 조종기, 수신기, 송신 모듈 주소
MAX_FRAME_LEN = 64                      # 주소 + 길이 포함 최대 프레임 크기

TYPE_GPS = 0x02
TYPE_VARIO = 0x07
TYPE_BATTERY = 0x08
TYPE_BARO_ALT = 0x09
TYPE_LINK_STATISTICS = 0x14
TYPE_ATTITUDE = 0x1E
TYPE_FLIGHT_MODE = 0x21

# EdgeTX 조종기 USB VCP (STM32 Virtual COM Port)
EDGETX_VID = 0x0483
EDGETX_PID = 0x5740


def crc8_dvb_s2(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


# ------------------------------------------------------------------------------------------------
# 프레임 분리
# ------------------------------------------------------------------------------------------------
class CrsfParser:
    """바이트 스트림을 넣으면 CRC 가 맞는 (type, payload) 를 내놓는다."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.frames = 0
        self.crc_errors = 0

    def feed(self, data: bytes) -> Iterator[Tuple[int, bytes]]:
        self.buf.extend(data)
        while True:
            # 동기 바이트 찾기
            while self.buf and self.buf[0] not in SYNC_BYTES:
                del self.buf[0]
            if len(self.buf) < 2:
                return
            length = self.buf[1]                      # 타입 + 페이로드 + CRC
            if length < 2 or length > MAX_FRAME_LEN - 2:
                del self.buf[0]                       # 잘못된 길이 → 다음 바이트부터 재동기
                continue
            total = length + 2
            if len(self.buf) < total:
                return                                # 나머지 바이트 대기
            frame = bytes(self.buf[:total])
            body = frame[2:-1]                        # 타입 + 페이로드
            if crc8_dvb_s2(body) != frame[-1]:
                self.crc_errors += 1
                del self.buf[0]
                continue
            del self.buf[:total]
            self.frames += 1
            yield body[0], body[1:]


# ------------------------------------------------------------------------------------------------
# 프레임 해석
# ------------------------------------------------------------------------------------------------
@dataclass
class Telemetry:
    gps: Dict[str, float] = field(default_factory=dict)
    link: Dict[str, int] = field(default_factory=dict)
    battery: Dict[str, float] = field(default_factory=dict)
    attitude: Dict[str, float] = field(default_factory=dict)
    baro_alt_m: Optional[float] = None
    vario_ms: Optional[float] = None
    flight_mode: Optional[str] = None
    last_gps_time: float = 0.0


def decode_gps(p: bytes) -> Dict[str, float]:
    lat, lon, gspd, hdg, alt, sats = struct.unpack(">iiHHHB", p[:15])
    return {
        "lat": lat / 1e7,               # 도
        "lon": lon / 1e7,               # 도
        "speed_kmh": gspd / 10.0,       # km/h
        "heading_deg": hdg / 100.0,     # 도
        "alt_m": alt - 1000,            # m (CRSF 는 +1000 오프셋)
        "sats": sats,
    }


def decode_link(p: bytes) -> Dict[str, int]:
    v = struct.unpack(">BBBbBBBBBb", p[:10])
    return {
        "rssi1_dbm": -v[0], "rssi2_dbm": -v[1], "lq": v[2], "snr": v[3],
        "antenna": v[4], "rf_mode": v[5], "tx_power": v[6],
        "dl_rssi_dbm": -v[7], "dl_lq": v[8], "dl_snr": v[9],
    }


def decode_battery(p: bytes) -> Dict[str, float]:
    volt, curr = struct.unpack(">HH", p[:4])
    used = int.from_bytes(p[4:7], "big")
    return {"voltage_v": volt / 10.0, "current_a": curr / 10.0,
            "used_mah": used, "remaining_pct": p[7]}


def decode_attitude(p: bytes) -> Dict[str, float]:
    pitch, roll, yaw = struct.unpack(">hhh", p[:6])   # rad x 10000
    k = 180.0 / 3.141592653589793 / 10000.0
    return {"pitch_deg": pitch * k, "roll_deg": roll * k, "yaw_deg": yaw * k}


def decode_baro_alt(p: bytes) -> float:
    raw = struct.unpack(">H", p[:2])[0]
    if raw & 0x8000:                     # MSB=1: m 단위
        return float(raw & 0x7FFF)
    return (raw - 10000) / 10.0          # MSB=0: dm 단위, -10000 오프셋


def apply_frame(t: Telemetry, ftype: int, p: bytes) -> Optional[str]:
    """프레임을 Telemetry 에 반영하고 종류 이름을 돌려준다 (모르는 타입이면 None)."""
    if ftype == TYPE_GPS and len(p) >= 15:
        t.gps = decode_gps(p)
        t.last_gps_time = time.time()
        return "GPS"
    if ftype == TYPE_LINK_STATISTICS and len(p) >= 10:
        t.link = decode_link(p)
        return "LINK"
    if ftype == TYPE_BATTERY and len(p) >= 8:
        t.battery = decode_battery(p)
        return "BATT"
    if ftype == TYPE_ATTITUDE and len(p) >= 6:
        t.attitude = decode_attitude(p)
        return "ATT"
    if ftype == TYPE_BARO_ALT and len(p) >= 2:
        t.baro_alt_m = decode_baro_alt(p)
        return "BARO"
    if ftype == TYPE_VARIO and len(p) >= 2:
        t.vario_ms = struct.unpack(">h", p[:2])[0] / 100.0
        return "VARIO"
    if ftype == TYPE_FLIGHT_MODE:
        t.flight_mode = p.split(b"\0", 1)[0].decode("ascii", "replace")
        return "MODE"
    return None


def format_status(t: Telemetry) -> str:
    parts = []
    if t.link:
        l = t.link
        parts.append(f"LQ {l['lq']:3d}% RSSI {l['rssi1_dbm']:4d}dBm SNR {l['snr']:3d} | "
                     f"DL LQ {l['dl_lq']:3d}% RSSI {l['dl_rssi_dbm']:4d}dBm")
    if t.gps:
        g = t.gps
        age = time.time() - t.last_gps_time
        parts.append(f"GPS {g['lat']:.7f},{g['lon']:.7f} alt {g['alt_m']:.0f}m "
                     f"spd {g['speed_kmh']:.1f}km/h hdg {g['heading_deg']:.1f} "
                     f"sat {g['sats']} ({age:.1f}s ago)")
    if t.battery:
        b = t.battery
        parts.append(f"BAT {b['voltage_v']:.1f}V {b['current_a']:.1f}A {b['remaining_pct']}%")
    if t.attitude:
        a = t.attitude
        parts.append(f"ATT R{a['roll_deg']:.1f} P{a['pitch_deg']:.1f} Y{a['yaw_deg']:.1f}")
    if t.flight_mode:
        parts.append(f"MODE {t.flight_mode}")
    return " | ".join(parts) if parts else "(텔레메트리 대기 중)"


# ------------------------------------------------------------------------------------------------
# 시리얼
# ------------------------------------------------------------------------------------------------
def list_ports() -> None:
    for p in serial.tools.list_ports.comports():
        vidpid = f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "----:----"
        mark = "  <- EdgeTX?" if (p.vid, p.pid) == (EDGETX_VID, EDGETX_PID) else ""
        print(f"{p.device:20s} {vidpid}  {p.description}{mark}")


def find_edgetx_port() -> Optional[str]:
    for p in serial.tools.list_ports.comports():
        if (p.vid, p.pid) == (EDGETX_VID, EDGETX_PID):
            return p.device
    return None


def run(port: str, baud: int, csv_path: Optional[str], raw: bool, period: float,
        reader: Optional[Callable[[], bytes]] = None, duration: Optional[float] = None) -> Telemetry:
    parser = CrsfParser()
    tel = Telemetry()
    ser = None
    if reader is None:
        # USB VCP 는 가상 포트라 보레이트 값은 실제 속도에 영향이 없다.
        ser = serial.Serial(port, baud, timeout=0.05)
        reader = lambda: ser.read(ser.in_waiting or 1)   # noqa: E731

    csv_file = open(csv_path, "a", newline="") if csv_path else None
    writer = csv.writer(csv_file) if csv_file else None
    if writer and csv_file.tell() == 0:
        writer.writerow(["pc_time", "lat", "lon", "alt_m", "speed_kmh", "heading_deg", "sats",
                         "lq", "rssi_dbm", "snr"])

    print(f"[INFO] {port} 수신 시작 (Ctrl+C 로 종료)")
    t0 = last_print = time.time()
    try:
        while duration is None or time.time() - t0 < duration:
            data = reader()
            for ftype, payload in parser.feed(data):
                kind = apply_frame(tel, ftype, payload)
                if kind is None and raw:
                    print(f"[RAW] type=0x{ftype:02X} len={len(payload)} {payload.hex(' ')}")
                if kind == "GPS" and writer:
                    g, l = tel.gps, tel.link
                    writer.writerow([f"{time.time():.3f}", f"{g['lat']:.7f}", f"{g['lon']:.7f}",
                                     g["alt_m"], g["speed_kmh"], g["heading_deg"], g["sats"],
                                     l.get("lq", ""), l.get("rssi1_dbm", ""), l.get("snr", "")])
                    csv_file.flush()
            now = time.time()
            if now - last_print >= period:
                last_print = now
                print(f"{time.strftime('%H:%M:%S')} {format_status(tel)}  "
                      f"[frames {parser.frames}, crcErr {parser.crc_errors}]")
    except KeyboardInterrupt:
        pass
    finally:
        if ser:
            ser.close()
        if csv_file:
            csv_file.close()
    return tel


def main() -> int:
    ap = argparse.ArgumentParser(description="EdgeTX USB 로 CRSF 텔레메트리 수신")
    ap.add_argument("--port", help="시리얼 포트 (예: COM5, /dev/ttyACM0). 생략하면 EdgeTX 자동 탐색")
    ap.add_argument("--baud", type=int, default=115200, help="VCP 라 무시되지만 일부 OS 용 (기본 115200)")
    ap.add_argument("--csv", help="GPS 수신 시마다 한 줄씩 기록할 CSV 파일")
    ap.add_argument("--raw", action="store_true", help="해석하지 않는 프레임도 16진수로 출력")
    ap.add_argument("--period", type=float, default=0.5, help="상태 출력 주기 [s] (기본 0.5)")
    ap.add_argument("--list", action="store_true", help="시리얼 포트 목록만 출력")
    args = ap.parse_args()

    if serial is None:
        print("pyserial 이 필요합니다:  pip install pyserial", file=sys.stderr)
        return 1
    if args.list:
        list_ports()
        return 0

    port = args.port or find_edgetx_port()
    if not port:
        print("[ERROR] EdgeTX 포트를 찾지 못했습니다. --list 로 확인 후 --port 를 지정하세요.", file=sys.stderr)
        return 1
    run(port, args.baud, args.csv, args.raw, args.period)
    return 0


if __name__ == "__main__":
    sys.exit(main())
