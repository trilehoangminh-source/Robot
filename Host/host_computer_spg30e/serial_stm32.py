# -*- coding: utf-8 -*-
"""
Module giao tiếp nhị phân UART Protocol V1.0 (115200 bps, 8N1, full duplex, không flow control)
giữa Host Computer (Python) và STM32 cho cánh tay robot 3-DOF SPG30E.

Khung bản tin (dùng chung cả 2 chiều, tổng 8 + LEN byte, 8–136 byte, không có EOF):
  AA 55 | VER (0x01) | ID (1B) | SEQ (0-255) | LEN (0-128) | PAYLOAD (LE) | CRC16 LE (2B)
          |<--------------- Vùng tính CRC-16/CCITT-FALSE ---------------->|

  - CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, RefIn/RefOut=false, XorOut=0 (binascii.crc_hqx(body, 0xFFFF)),
    truyền byte thấp trước (<H). Kiểm chuẩn: b"123456789" -> 0x29B1.
  - Đơn vị trên đường truyền: góc rad (IEEE754 float32 <f), vận tốc rad/s, thời gian ms (uint32 <I),
    thứ tự J1 (Base), J2 (Shoulder), J3 (Elbow). Tuyệt đối không gửi NaN/Inf!
  - Quỹ đạo: TRAJECTORY_BEGIN (0x22) -> TRAJECTORY_POINT (0x21, tối đa 128 điểm, chờ ACK từng điểm)
             -> TRAJECTORY_START (0x23) -> STM32 báo EVENT TRAJECTORY_DONE (0xA1, event=0x03).
  - HEARTBEAT (0x50): gửi định kỳ mỗi 100 ms (không chờ ACK); communication timeout = 500 ms.
  - Telemetry: JOINT_STATE (0x90, 34 byte) gửi lên mỗi 20 ms -> cập nhật góc q, vận tốc dq, công tắc & lỗi!
"""

import binascii
from dataclasses import dataclass
import math
import struct
import time
from typing import Callable, Dict, List, Optional, Tuple

try:
    import serial
    import serial.tools.list_ports
    HAS_PYSERIAL = True
except ImportError:
    serial = None
    HAS_PYSERIAL = False


# =====================================================================
# HẰNG SỐ GIAO THỨC UART PROTOCOL V1.0
# =====================================================================
SOF_BYTES = b"\xAA\x55"
PROTO_VERSION = 0x01
MAX_PAYLOAD_LEN = 128
MAX_TRAJECTORY_POINTS = 128

# 1. Host -> STM32 Command IDs
CMD_PING = 0x01
CMD_GET_INFO = 0x02
CMD_GET_STATE = 0x03
CMD_ENABLE = 0x10
CMD_DISABLE = 0x11
CMD_HOME = 0x12
CMD_SET_JOINT = 0x20
CMD_TRAJECTORY_POINT = 0x21
CMD_TRAJECTORY_BEGIN = 0x22
CMD_TRAJECTORY_START = 0x23
CMD_TRAJECTORY_CLEAR = 0x24
CMD_GRIPPER = 0x30
CMD_STOP = 0x40
CMD_RESET_FAULT = 0x41
CMD_HEARTBEAT = 0x50

# 2. STM32 -> Host Message IDs
MSG_ACK = 0x80
MSG_NACK = 0x81
MSG_PONG = 0x82
MSG_ROBOT_INFO = 0x83
MSG_STATE_REPLY = 0x84
MSG_JOINT_STATE = 0x90
MSG_CONTROL_DEBUG = 0x91
MSG_FAULT = 0xA0
MSG_EVENT = 0xA1

CMD_NAMES: Dict[int, str] = {
    CMD_PING: "PING",
    CMD_GET_INFO: "GET_INFO",
    CMD_GET_STATE: "GET_STATE",
    CMD_ENABLE: "ENABLE",
    CMD_DISABLE: "DISABLE",
    CMD_HOME: "HOME",
    CMD_SET_JOINT: "SET_JOINT",
    CMD_TRAJECTORY_POINT: "TRAJECTORY_POINT",
    CMD_TRAJECTORY_BEGIN: "TRAJECTORY_BEGIN",
    CMD_TRAJECTORY_START: "TRAJECTORY_START",
    CMD_TRAJECTORY_CLEAR: "TRAJECTORY_CLEAR",
    CMD_GRIPPER: "GRIPPER",
    CMD_STOP: "STOP",
    CMD_RESET_FAULT: "RESET_FAULT",
    CMD_HEARTBEAT: "HEARTBEAT",
    MSG_ACK: "ACK",
    MSG_NACK: "NACK",
    MSG_PONG: "PONG",
    MSG_ROBOT_INFO: "ROBOT_INFO",
    MSG_STATE_REPLY: "STATE_REPLY",
    MSG_JOINT_STATE: "JOINT_STATE",
    MSG_CONTROL_DEBUG: "CONTROL_DEBUG",
    MSG_FAULT: "FAULT",
    MSG_EVENT: "EVENT",
}

ROBOT_STATE_NAMES: Dict[int, str] = {
    0x00: "INIT",
    0x01: "IDLE",
    0x02: "HOMING",
    0x03: "READY",
    0x04: "RUNNING",
    0x05: "STOPPED",
    0x06: "FAULT",
}

EVENT_CODE_NAMES: Dict[int, str] = {
    0x01: "HOMING_DONE",
    0x02: "MOTION_DONE",
    0x03: "TRAJECTORY_DONE",
    0x04: "STOP_DONE",
}

NACK_ERROR_NAMES: Dict[int, str] = {
    0x01: "Unsupported command",
    0x02: "Invalid payload length",
    0x03: "Invalid parameter",
    0x04: "Invalid robot state",
    0x05: "Not homed",
    0x06: "Joint limit exceeded",
    0x07: "Buffer full",
    0x08: "Trajectory invalid",
    0x09: "Robot busy",
    0x0A: "Fault active",
    0x0B: "Not implemented",
    0x0C: "Sequence conflict",
}

FAULT_BIT_NAMES: List[Tuple[int, str]] = [
    (0x0001, "Communication timeout"),
    (0x0002, "Joint position limit"),
    (0x0004, "Limit switch fault"),
    (0x0008, "Encoder feedback fault"),
    (0x0010, "Tracking error exceeded"),
    (0x0020, "Homing timeout"),
    (0x0040, "Motor/driver fault"),
    (0x0080, "Control deadline missed"),
    (0x0100, "Trajectory fault"),
    (0x0200, "Emergency stop"),
]


def decode_fault_flags(mask: int) -> List[str]:
    return [name for bit, name in FAULT_BIT_NAMES if (mask & bit)]


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, RefIn/RefOut=False, XorOut=0."""
    return binascii.crc_hqx(data, 0xFFFF) & 0xFFFF


def build_frame(msg_id: int, seq: int, payload: bytes = b"") -> bytes:
    """Đóng gói bản tin nhị phân UART Protocol V1.0 chuẩn (8 + LEN byte)."""
    if len(payload) > MAX_PAYLOAD_LEN:
        raise ValueError(f"Payload too long ({len(payload)} > {MAX_PAYLOAD_LEN})")
    body = struct.pack("<BBBB", PROTO_VERSION, msg_id & 0xFF, seq & 0xFF, len(payload)) + payload
    crc = crc16_ccitt_false(body)
    return SOF_BYTES + body + struct.pack("<H", crc)


def format_hex(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


@dataclass
class UartFrame:
    ver: int
    msg_id: int
    seq: int
    payload: bytes


@dataclass
class JointStateTelemetry:
    timestamp_ms: int
    q_rad: Tuple[float, float, float]
    dq_rad_s: Tuple[float, float, float]
    q_deg: Tuple[float, float, float]
    dq_deg_s: Tuple[float, float, float]
    state: int
    state_name: str
    limit_flags: int
    homing_flags: int
    fault_flags: int
    gripper_state: int  # 0=open, 1=close, 2=unknown


class UartV1StreamParser:
    """
    Bộ tách frame theo luồng byte (stream parser) chuẩn UART Protocol V1.0:
      - Xử lý an toàn trường hợp 1 lần đọc nhận thiếu byte hoặc nhận gộp nhiều frame liên tiếp.
      - Kiểm tra SOF (AA 55), VER (0x01), LEN (<=128), CRC16-LE.
      - Lặng lẽ bỏ qua frame lỗi CRC và tự đồng bộ lại SOF tiếp theo (không ACK/NACK frame lỗi).
    """

    def __init__(self):
        self._buf = bytearray()
        self.crc_errors: int = 0

    def clear(self):
        self._buf.clear()

    def feed(self, chunk: bytes) -> List[UartFrame]:
        if chunk:
            self._buf.extend(chunk)
        frames: List[UartFrame] = []

        while True:
            # Tìm SOF = 0xAA 0x55
            sof_idx = self._buf.find(SOF_BYTES)
            if sof_idx < 0:
                # Giữ lại byte cuối cùng nếu đúng là 0xAA (có thể bắt đầu SOF ở chunk sau)
                if len(self._buf) > 0 and self._buf[-1] == 0xAA:
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                break
            if sof_idx > 0:
                del self._buf[:sof_idx]

            # Cần tối thiểu 6 byte header (AA 55 VER ID SEQ LEN)
            if len(self._buf) < 6:
                break

            ver = self._buf[2]
            msg_id = self._buf[3]
            seq = self._buf[4]
            plen = self._buf[5]

            if ver != PROTO_VERSION or plen > MAX_PAYLOAD_LEN:
                # Header không hợp lệ -> trượt qua 1 byte để tìm SOF kế tiếp
                del self._buf[:1]
                continue

            total_len = 8 + plen
            if len(self._buf) < total_len:
                # Chưa đủ byte của frame hiện tại -> đợi chunk sau
                break

            raw = bytes(self._buf[:total_len])
            body = raw[2 : 6 + plen]
            rx_crc = struct.unpack_from("<H", raw, 6 + plen)[0]
            calc_crc = crc16_ccitt_false(body)
            if rx_crc != calc_crc:
                self.crc_errors += 1
                del self._buf[:2]  # Bỏ SOF giả / frame nhiễu, tìm lại SOF tiếp theo
                continue

            del self._buf[:total_len]
            frames.append(UartFrame(ver=ver, msg_id=msg_id, seq=seq, payload=raw[6 : 6 + plen]))

        return frames


def parse_joint_state_payload(payload: bytes) -> Optional[JointStateTelemetry]:
    if len(payload) != 34:
        return None
    vals = struct.unpack("<I6fBBBHB", payload)
    ts = int(vals[0])
    q_rad = (float(vals[1]), float(vals[2]), float(vals[3]))
    dq_rad = (float(vals[4]), float(vals[5]), float(vals[6]))
    state = int(vals[7])
    lim_f = int(vals[8])
    hom_f = int(vals[9])
    flt_f = int(vals[10])
    grip_s = int(vals[11])
    return JointStateTelemetry(
        timestamp_ms=ts,
        q_rad=q_rad,
        dq_rad_s=dq_rad,
        q_deg=(math.degrees(q_rad[0]), math.degrees(q_rad[1]), math.degrees(q_rad[2])),
        dq_deg_s=(math.degrees(dq_rad[0]), math.degrees(dq_rad[1]), math.degrees(dq_rad[2])),
        state=state,
        state_name=ROBOT_STATE_NAMES.get(state, f"0x{state:02X}"),
        limit_flags=lim_f,
        homing_flags=hom_f,
        fault_flags=flt_f,
        gripper_state=grip_s,
    )


class STM32UartV1Comm:
    """
    Trình điều khiển giao tiếp UART Protocol V1.0 (115200 bps, 8N1, không flow control)
    giữa Host Computer và STM32. Giữ thêm alias STM32UsbCdcComm để tương thích ngược import.
    """

    def __init__(
        self,
        log_callback: Optional[Callable[[str], None]] = None,
        state_callback: Optional[Callable[[JointStateTelemetry], None]] = None,
        event_callback: Optional[Callable[[int, int, int], None]] = None,
        fault_callback: Optional[Callable[[int, int], None]] = None,
    ):
        self._ser = None
        self.simulation_mode: bool = True
        self.port_name: str = ""
        self.baudrate: int = 115200
        self.seq: int = 0
        self.traj_id_counter: int = 1
        self.is_enabled: bool = False
        self.robot_state_name: str = "MÔ PHỎNG"
        self.last_frame: bytes = b""
        self.parser = UartV1StreamParser()
        self._log_cb = log_callback
        self._state_cb = state_callback
        self._event_cb = event_callback
        self._fault_cb = fault_callback

    def _log(self, msg: str):
        if self._log_cb:
            self._log_cb(msg)

    def _next_seq(self) -> int:
        s = self.seq
        self.seq = (self.seq + 1) & 0xFF
        return s

    @staticmethod
    def list_ports() -> List[Tuple[str, str]]:
        if not HAS_PYSERIAL:
            return []
        return [(p.device, f"{p.device} — {p.description or 'UART Serial'}") for p in serial.tools.list_ports.comports()]

    @property
    def is_connected(self) -> bool:
        return (self._ser is not None) and bool(getattr(self._ser, "is_open", False))

    def connect(self, port: str, baudrate: int = 115200) -> Tuple[bool, str]:
        if not HAS_PYSERIAL:
            return False, "Chưa cài pyserial (pip install pyserial)."
        self.disconnect()
        try:
            # UART chuẩn: 115200 bps, 8N1, full duplex, không flow control
            self._ser = serial.Serial(
                port=port,
                baudrate=int(baudrate),
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
                timeout=0.05,
                write_timeout=0.5,
            )
            time.sleep(0.1)
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
            self.parser.clear()
            self.port_name = port
            self.baudrate = int(baudrate)
            self.simulation_mode = False
            self.is_enabled = False
            self.robot_state_name = "CONNECTED"
            self._log(f"[UART V1.0] Đã kết nối STM32 tại {port} ({self.baudrate} bps, 8N1, no flow control).")
            return True, f"UART V1.0 ({port})"
        except Exception as exc:
            self._ser = None
            self.simulation_mode = True
            self.is_enabled = False
            self.robot_state_name = "MÔ PHỎNG"
            err = f"Không thể mở cổng {port}: {exc}"
            self._log(f"[ERROR] {err}")
            return False, err

    def disconnect(self):
        if self._ser is not None:
            try:
                if self._ser.is_open:
                    self._ser.close()
                self._log(f"[UART V1.0] Đã ngắt kết nối {self.port_name}.")
            except Exception:
                pass
        self._ser = None
        self.simulation_mode = True
        self.is_enabled = False
        self.robot_state_name = "MÔ PHỎNG"

    def _validate_floats(self, *vals: float) -> bool:
        return all(math.isfinite(float(v)) for v in vals)

    def send_frame(
        self,
        msg_id: int,
        payload: bytes = b"",
        seq: Optional[int] = None,
        desc: str = "",
        silent: bool = False,
    ) -> Tuple[bool, bytes, int]:
        """Đóng gói và gửi 1 frame UART V1.0 (tự sinh SEQ 0–255 nếu chưa truyền)."""
        use_seq = (seq & 0xFF) if seq is not None else self._next_seq()
        frame = build_frame(msg_id, use_seq, payload)
        self.last_frame = frame
        cmd_nm = CMD_NAMES.get(msg_id, f"0x{msg_id:02X}")
        tag_desc = f" {desc}" if desc else ""

        if self.is_connected:
            try:
                self._ser.write(frame)
                self._ser.flush()
                if not silent:
                    self._log(f"[TX UART] {cmd_nm} (seq={use_seq}){tag_desc} | {format_hex(frame)}")
                return True, frame, use_seq
            except Exception as exc:
                self._log(f"[ERROR] Mất kết nối UART ({self.port_name}): {exc}")
                self.disconnect()
                return False, frame, use_seq
        else:
            if not silent:
                self._log(f"[SIM UART] {cmd_nm} (seq={use_seq}){tag_desc} | {format_hex(frame)}")
            return True, frame, use_seq

    def send_raw_hex(self, hex_str: str) -> Tuple[bool, str]:
        """Gửi trực tiếp chuỗi byte Hex (VD: 'AA 55 01 01 00 00 44 C5') để test thủ công."""
        try:
            raw = bytes.fromhex(hex_str.replace(",", " "))
        except ValueError as exc:
            return False, f"Chuỗi Hex không hợp lệ: {exc}"
        self.last_frame = raw
        if self.is_connected:
            try:
                self._ser.write(raw)
                self._ser.flush()
                self._log(f"[TX RAW] {format_hex(raw)}")
                return True, format_hex(raw)
            except Exception as exc:
                self._log(f"[ERROR] Lỗi gửi RAW: {exc}")
                self.disconnect()
                return False, str(exc)
        self._log(f"[SIM RAW] {format_hex(raw)}")
        return True, format_hex(raw)

    def _send_and_wait_ack(
        self,
        msg_id: int,
        payload: bytes = b"",
        desc: str = "",
        timeout_s: float = 0.10,
        retries: int = 2,
        silent: bool = False,
    ) -> Tuple[bool, str]:
        """
        Gửi lệnh chuẩn UART V1.0 với ACK timeout = 100 ms; retry giữ nguyên SEQ và nội dung.
        Ở chế độ mô phỏng trả về True ngay lập tức.
        """
        seq = self._next_seq()
        if not self.is_connected:
            ok, _, _ = self.send_frame(msg_id, payload, seq=seq, desc=desc, silent=silent)
            return ok, "SIM_OK"

        for attempt in range(retries + 1):
            ok, _, _ = self.send_frame(msg_id, payload, seq=seq, desc=desc, silent=(silent or attempt > 0))
            if not ok:
                return False, "Mất kết nối UART"
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                frames = self._read_available_frames()
                for fr in frames:
                    if fr.msg_id == MSG_ACK and fr.seq == seq and len(fr.payload) >= 2:
                        req_id, status = struct.unpack_from("<BB", fr.payload, 0)
                        if req_id == msg_id:
                            return True, f"ACK status=0x{status:02X}"
                    elif fr.msg_id == MSG_NACK and fr.seq == seq and len(fr.payload) >= 2:
                        req_id, err_c = struct.unpack_from("<BB", fr.payload, 0)
                        if req_id == msg_id:
                            err_nm = NACK_ERROR_NAMES.get(err_c, f"0x{err_c:02X}")
                            self._log(f"[RX NACK] {CMD_NAMES.get(req_id, req_id)}: {err_nm} (0x{err_c:02X})")
                            return False, f"NACK: {err_nm}"
                    else:
                        self._dispatch_frame(fr)
                time.sleep(0.005)
        cmd_nm = CMD_NAMES.get(msg_id, f"0x{msg_id:02X}")
        self._log(f"[TIMEOUT] Không nhận được ACK cho {cmd_nm} (seq={seq}) sau {retries+1} lần thử.")
        return False, f"Timeout ACK {cmd_nm}"

    # -------------------- 15 Lệnh Host -> STM32 chuẩn UART V1.0 --------------------
    def send_ping(self) -> Tuple[bool, bytes, int]:
        return self.send_frame(CMD_PING)

    def send_get_info(self) -> Tuple[bool, bytes, int]:
        return self.send_frame(CMD_GET_INFO)

    def send_get_state(self) -> Tuple[bool, bytes, int]:
        return self.send_frame(CMD_GET_STATE)

    def send_enable(self) -> Tuple[bool, bytes, int]:
        ok, fr, sq = self.send_frame(CMD_ENABLE)
        if ok and not self.is_connected:
            self.is_enabled = True
        return ok, fr, sq

    def send_disable(self) -> Tuple[bool, bytes, int]:
        ok, fr, sq = self.send_frame(CMD_DISABLE)
        self.is_enabled = False
        return ok, fr, sq

    def send_home(self) -> Tuple[bool, bytes, int]:
        return self.send_frame(CMD_HOME)

    def send_set_joint_deg(
        self,
        q1_deg: float,
        q2_deg: float,
        q3_deg: float,
        silent: bool = False,
    ) -> Tuple[bool, bytes, int]:
        """Gửi SET_JOINT (0x20): tự chuyển độ -> radian (<3f, 12 byte) và chặn NaN/Inf."""
        if not self._validate_floats(q1_deg, q2_deg, q3_deg):
            self._log("[ERROR] Từ chối gửi SET_JOINT chứa NaN/Inf!")
            return False, b"", self.seq
        r1, r2, r3 = math.radians(q1_deg), math.radians(q2_deg), math.radians(q3_deg)
        payload = struct.pack("<3f", r1, r2, r3)
        desc = f"q=({q1_deg:.1f}°, {q2_deg:.1f}°, {q3_deg:.1f}°) = ({r1:.3f}, {r2:.3f}, {r3:.3f}) rad"
        return self.send_frame(CMD_SET_JOINT, payload, desc=desc, silent=silent)

    def send_gripper(self, close: bool, silent: bool = False) -> Tuple[bool, bytes, int]:
        """Gửi GRIPPER (0x30): 0 = open, 1 = close (<B, 1 byte)."""
        val = 1 if close else 0
        return self.send_frame(CMD_GRIPPER, struct.pack("<B", val), desc=("CLOSE(1)" if val else "OPEN(0)"), silent=silent)

    def send_stop(self) -> Tuple[bool, bytes, int]:
        """STOP (0x40): ưu tiên cao nhất, gửi ngay không chờ request thường."""
        self.is_enabled = False
        return self.send_frame(CMD_STOP)

    def send_reset_fault(self) -> Tuple[bool, bytes, int]:
        return self.send_frame(CMD_RESET_FAULT)

    def send_heartbeat(self) -> Tuple[bool, bytes, int]:
        """HEARTBEAT (0x50): gửi mỗi 100 ms khi đang kết nối, không ACK, không spam log."""
        if not self.is_connected:
            return True, b"", self.seq
        return self.send_frame(CMD_HEARTBEAT, silent=True)

    def send_trajectory_clear(self) -> Tuple[bool, bytes, int]:
        return self.send_frame(CMD_TRAJECTORY_CLEAR)

    def upload_and_start_trajectory(
        self,
        time_s: List[float],
        q_deg_list: List[Tuple[float, float, float]],
    ) -> Tuple[bool, int, str]:
        """
        Nạp và chạy quỹ đạo đúng chuẩn UART V1.0:
          TRAJECTORY_BEGIN (0x22) -> TRAJECTORY_POINT (0x21, chờ ACK từng điểm, tối đa 128 điểm)
          -> TRAJECTORY_START (0x23) -> STM32 tự thực thi và báo EVENT TRAJECTORY_DONE (0xA1).
        """
        n_pts = len(q_deg_list)
        if n_pts < 2 or n_pts != len(time_s):
            return False, 0, "Quỹ đạo không hợp lệ (cần >= 2 điểm)"
        if n_pts > MAX_TRAJECTORY_POINTS:
            return False, 0, f"Vượt giới hạn tối đa {MAX_TRAJECTORY_POINTS} waypoint của UART V1.0 ({n_pts} điểm)"

        traj_id = self.traj_id_counter & 0xFFFF
        self.traj_id_counter = (self.traj_id_counter % 65534) + 1

        # 1. TRAJECTORY_BEGIN (0x22): <HH (traj_id, point_count)
        ok_b, msg_b = self._send_and_wait_ack(
            CMD_TRAJECTORY_BEGIN,
            struct.pack("<HH", traj_id, n_pts),
            desc=f"traj_id={traj_id}, count={n_pts}",
        )
        if not ok_b:
            return False, traj_id, f"TRAJECTORY_BEGIN thất bại: {msg_b}"

        # 2. TRAJECTORY_POINT (0x21) × N: <HHI3f (traj_id, index, time_ms, q1_rad, q2_rad, q3_rad)
        t0 = float(time_s[0])
        prev_ms = -1
        for idx, (tk, qd) in enumerate(zip(time_s, q_deg_list)):
            if not self._validate_floats(tk, qd[0], qd[1], qd[2]):
                return False, traj_id, f"Điểm #{idx} chứa NaN/Inf!"
            t_ms = 0 if idx == 0 else max(prev_ms + 1, int(round((float(tk) - t0) * 1000.0)))
            prev_ms = t_ms
            r1, r2, r3 = math.radians(qd[0]), math.radians(qd[1]), math.radians(qd[2])
            payload = struct.pack("<HHI3f", traj_id, idx, t_ms, r1, r2, r3)
            # Trong chế độ mô phỏng chỉ in mẫu đầu & mẫu cuối để log gọn sạch
            silent_pt = (not self.is_connected) and (idx not in (0, n_pts - 1))
            ok_p, msg_p = self._send_and_wait_ack(
                CMD_TRAJECTORY_POINT,
                payload,
                desc=f"id={traj_id} #{idx}/{n_pts-1} t={t_ms}ms q=({r1:.2f},{r2:.2f},{r3:.2f})rad",
                silent=silent_pt,
            )
            if not ok_p:
                return False, traj_id, f"TRAJECTORY_POINT #{idx} thất bại: {msg_p}"

        # 3. TRAJECTORY_START (0x23): <H (traj_id)
        ok_s, msg_s = self._send_and_wait_ack(
            CMD_TRAJECTORY_START,
            struct.pack("<H", traj_id),
            desc=f"traj_id={traj_id}",
        )
        if not ok_s:
            return False, traj_id, f"TRAJECTORY_START thất bại: {msg_s}"

        return True, traj_id, f"Đã nạp & chạy quỹ đạo traj_id={traj_id} ({n_pts} điểm) theo UART V1.0"

    # -------------------- Nhận & giải mã 9 loại bản tin STM32 -> Host --------------------
    def _read_available_frames(self) -> List[UartFrame]:
        if not self.is_connected:
            return []
        try:
            n = self._ser.in_waiting
            if n <= 0:
                return []
            chunk = self._ser.read(n)
            return self.parser.feed(chunk)
        except Exception as exc:
            self._log(f"[ERROR] Lỗi đọc UART: {exc}")
            self.disconnect()
            return []

    def _dispatch_frame(self, fr: UartFrame):
        mid = fr.msg_id
        pl = fr.payload

        if mid == MSG_ACK and len(pl) >= 2:
            req_id, status = struct.unpack_from("<BB", pl, 0)
            if req_id == CMD_ENABLE:
                self.is_enabled = True
            elif req_id in (CMD_DISABLE, CMD_STOP):
                self.is_enabled = False
            self._log(f"[RX ACK] {CMD_NAMES.get(req_id, f'0x{req_id:02X}')} (seq={fr.seq}) status=0x{status:02X}")

        elif mid == MSG_NACK and len(pl) >= 2:
            req_id, err_c = struct.unpack_from("<BB", pl, 0)
            err_nm = NACK_ERROR_NAMES.get(err_c, f"0x{err_c:02X}")
            self._log(f"[RX NACK] {CMD_NAMES.get(req_id, f'0x{req_id:02X}')} (seq={fr.seq}) err={err_nm} (0x{err_c:02X})")

        elif mid == MSG_PONG:
            self._log(f"[RX PONG] STM32 phản hồi sống! (seq={fr.seq})")

        elif mid == MSG_ROBOT_INFO and len(pl) == 8:
            maj, mino, pat, jcnt, max_pl, tcap = struct.unpack("<BBBBHH", pl)
            self._log(f"[RX ROBOT_INFO] FW v{maj}.{mino}.{pat} | {jcnt}-DOF | max_payload={max_pl}B | traj_cap={tcap} pts")

        elif mid in (MSG_JOINT_STATE, MSG_STATE_REPLY):
            st = parse_joint_state_payload(pl)
            if st is not None:
                self.robot_state_name = st.state_name
                if self._state_cb:
                    self._state_cb(st)
                if mid == MSG_STATE_REPLY:
                    flts = ", ".join(decode_fault_flags(st.fault_flags)) or "None"
                    self._log(
                        f"[RX STATE_REPLY] state={st.state_name} | q=({st.q_deg[0]:.1f}°, {st.q_deg[1]:.1f}°, {st.q_deg[2]:.1f}°) | "
                        f"lim=0b{st.limit_flags:03b} hom=0b{st.homing_flags:03b} fault={flts}"
                    )

        elif mid == MSG_CONTROL_DEBUG and len(pl) == 40:
            vals = struct.unpack("<I9f", pl)
            ts = vals[0]
            qref = tuple(math.degrees(x) for x in vals[1:4])
            err = tuple(math.degrees(x) for x in vals[4:7])
            u = vals[7:10]
            self._log(
                f"[RX CTRL_DBG t={ts}ms] ref=({qref[0]:.1f},{qref[1]:.1f},{qref[2]:.1f})° "
                f"err=({err[0]:.2f},{err[1]:.2f},{err[2]:.2f})° u=({u[0]:.2f},{u[1]:.2f},{u[2]:.2f})"
            )

        elif mid == MSG_FAULT and len(pl) == 6:
            ts, flt = struct.unpack("<IH", pl)
            self.robot_state_name = "FAULT"
            names = ", ".join(decode_fault_flags(flt)) or f"0x{flt:04X}"
            self._log(f"[RX FAULT t={ts}ms] ⚠ {names} (mask=0x{flt:04X})")
            if self._fault_cb:
                self._fault_cb(ts, flt)

        elif mid == MSG_EVENT and len(pl) == 5:
            ev_c, tid, det = struct.unpack("<BHH", pl)
            ev_nm = EVENT_CODE_NAMES.get(ev_c, f"0x{ev_c:02X}")
            self._log(f"[RX EVENT] {ev_nm} (traj_id={tid}, detail={det})")
            if self._event_cb:
                self._event_cb(ev_c, tid, det)

        else:
            self._log(f"[RX FRAME] id=0x{mid:02X} seq={fr.seq} len={len(pl)} | {format_hex(pl)}")

    def poll_rx(self):
        """Đọc và xử lý tất cả các frame nhận được từ STM32 (không chặn GUI)."""
        for fr in self._read_available_frames():
            self._dispatch_frame(fr)

    def inject_sim_joint_state(self, q_deg: Tuple[float, float, float], dq_deg_s: Tuple[float, float, float] = (0.0, 0.0, 0.0), state: int = 0x03):
        """Đóng gói và giải mã thử 1 frame JOINT_STATE (0x90) đúng chuẩn nhị phân để test đồ thị Encoder khi không có mạch."""
        ts = int(time.monotonic() * 1000) & 0xFFFFFFFF
        payload = struct.pack(
            "<I6fBBBHB",
            ts,
            math.radians(q_deg[0]), math.radians(q_deg[1]), math.radians(q_deg[2]),
            math.radians(dq_deg_s[0]), math.radians(dq_deg_s[1]), math.radians(dq_deg_s[2]),
            state, 0, 0b111, 0, 0,
        )
        frame = build_frame(MSG_JOINT_STATE, self._next_seq(), payload)
        for fr in self.parser.feed(frame):
            self._dispatch_frame(fr)


# Alias giữ tương thích import cũ
STM32UsbCdcComm = STM32UartV1Comm
