#!/home/ian/.local/share/uv/tools/pyocd/bin/python
"""
ESP32-S3 高速流水线 Wi-Fi SWD 远程烧录脚本（复用 pyocd + NXP.MIMXRT1064_DFP 官方烧录算法）
用法：
  wifi_flash.py [axf_or_hex_path] [esp32_ip] [port] [delay_nops]
默认：
  wifi_flash.py demo/mdk/Objects/rt1064.axf 10.126.5.29 8082 28
"""
import os
import socket
import struct
import sys
import time
from typing import Callable, Optional, Sequence, Set, Union

from pyocd.core import exceptions
from pyocd.core.session import Session
from pyocd.flash.file_programmer import FileProgrammer
from pyocd.probe.debug_probe import DebugProbe

CMD_PING = 0x01
CMD_CONNECT = 0x02
CMD_DISCONNECT = 0x03
CMD_RESET = 0x04
CMD_SWJ_SEQ = 0x05
CMD_XFER = 0x06
CMD_READ_AP_BLOCK = 0x07
CMD_WRITE_AP_BLOCK = 0x08
CMD_SET_DELAY = 0x09

# SWD2 流水线无应答高速指令
CMD_SWJ_SEQ_NR = 0x15
CMD_XFER_WRITE_NR = 0x16
CMD_WRITE_AP_BLOCK_NR = 0x18
CMD_SYNC = 0x1F

ACK_OK = 1
ACK_WAIT = 2
ACK_FAULT = 4
ACK_PARITY_ERR = 8

MAX_BLOCK_WORDS_V1 = 512
MAX_BLOCK_WORDS_V2 = 2048


def make_swd_req(ap_n_dp: int, r_n_w: int, addr: int) -> int:
    a2 = (addr >> 2) & 1
    a3 = (addr >> 3) & 1
    parity = (ap_n_dp ^ r_n_w ^ a2 ^ a3) & 1
    return (
        0x81
        | ((ap_n_dp & 1) << 1)
        | ((r_n_w & 1) << 2)
        | (a2 << 3)
        | (a3 << 4)
        | (parity << 5)
    )


class Esp32SwdProbe(DebugProbe):
    def __init__(self, host: str = "10.126.5.29", port: int = 8082, delay_param: int = 28):
        super().__init__()
        self._host = host
        self._port = port
        self._delay_param = delay_param
        self._sock: Optional[socket.socket] = None
        self._is_open = False
        self._protocol = None
        self._reset_asserted = False
        self._v2 = False
        self._max_block = MAX_BLOCK_WORDS_V1
        self._tx_buf = bytearray()
        self._pending_writes = False
        self._caps: Set[DebugProbe.Capability] = {
            DebugProbe.Capability.SWJ_SEQUENCE,
        }

    @property
    def description(self) -> str:
        ver = "v2-pipelined" if self._v2 else "v1"
        return f"ESP32-S3 Wi-Fi SWD Bridge {ver} ({self._host}:{self._port})"

    @property
    def vendor_name(self) -> str:
        return "ESP32-S3"

    @property
    def product_name(self) -> str:
        return "WiFi-SWD-Bridge"

    @property
    def supported_wire_protocols(self) -> Set[DebugProbe.Protocol]:
        return {DebugProbe.Protocol.DEFAULT, DebugProbe.Protocol.SWD}

    @property
    def unique_id(self) -> str:
        return f"esp32swd:{self._host}:{self._port}"

    @property
    def wire_protocol(self) -> Optional[DebugProbe.Protocol]:
        return self._protocol

    @property
    def is_open(self) -> bool:
        return self._is_open

    @property
    def capabilities(self) -> Set[DebugProbe.Capability]:
        return self._caps

    def _recv_exact(self, n: int) -> bytes:
        assert self._sock is not None
        buf = bytearray()
        while len(buf) < n:
            chunk = self._sock.recv(n - len(buf))
            if not chunk:
                raise exceptions.ProbeDisconnected("ESP32 SWD TCP disconnected")
            buf.extend(chunk)
        return bytes(buf)

    def _check_ack(self, ack: int, ctx: str) -> None:
        if ack == ACK_OK:
            return
        if ack == ACK_FAULT:
            raise exceptions.TransferFaultError(f"SWD FAULT in {ctx}")
        if ack == ACK_WAIT:
            raise exceptions.TransferTimeoutError(f"SWD WAIT timeout in {ctx}")
        if ack == ACK_PARITY_ERR:
            raise exceptions.TransferError(f"SWD parity error in {ctx}")
        raise exceptions.TransferError(f"SWD ACK=0x{ack:02X} in {ctx}")

    def _queue_nr(self, data: bytes) -> None:
        self._tx_buf.extend(data)
        self._pending_writes = True
        if len(self._tx_buf) >= 16384:
            assert self._sock is not None
            self._sock.sendall(self._tx_buf)
            self._tx_buf.clear()

    def _sync_pipeline(self) -> None:
        if not self._pending_writes:
            return
        assert self._sock is not None
        self._tx_buf.append(CMD_SYNC)
        self._sock.sendall(self._tx_buf)
        self._tx_buf.clear()
        self._pending_writes = False
        ack = self._recv_exact(1)[0]
        self._check_ack(ack, "pipelined_write_sync")

    def open(self) -> None:
        s = socket.create_connection((self._host, self._port), timeout=5.0)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(12.0)
        self._sock = s
        s.sendall(bytes([CMD_PING]))
        rsp = self._recv_exact(5)
        if rsp == b"\x00SWD2":
            self._v2 = True
            self._max_block = MAX_BLOCK_WORDS_V2
            d = self._delay_param
        elif rsp == b"\x00SWD1":
            self._v2 = False
            self._max_block = MAX_BLOCK_WORDS_V1
            d = min(self._delay_param, 4)
        else:
            raise exceptions.ProbeError(f"Unexpected PING response: {rsp!r}")
        s.sendall(bytes([CMD_SET_DELAY, d & 0xFF]))
        if self._recv_exact(1) != b"\x00":
            raise exceptions.ProbeError("SET_DELAY failed")
        self._is_open = True

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sync_pipeline()
                self._sock.sendall(bytes([CMD_DISCONNECT]))
                self._recv_exact(1)
            except Exception:
                pass
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        self._tx_buf.clear()
        self._pending_writes = False
        self._is_open = False
        self._protocol = None

    def connect(self, protocol: Optional[DebugProbe.Protocol] = None) -> None:
        assert self._sock is not None
        self._sock.sendall(bytes([CMD_CONNECT]))
        if self._recv_exact(1) != b"\x00":
            raise exceptions.ProbeError("SWD CONNECT failed")
        self._protocol = DebugProbe.Protocol.SWD

    def disconnect(self) -> None:
        if self._sock is not None:
            try:
                self._sync_pipeline()
                self._sock.sendall(bytes([CMD_DISCONNECT]))
                self._recv_exact(1)
            except Exception:
                pass
        self._protocol = None

    def set_clock(self, frequency: float) -> None:
        pass

    def swj_sequence(self, length: int, bits: int) -> None:
        assert self._sock is not None
        nbytes = (length + 7) // 8
        payload = bits.to_bytes(nbytes, "little")
        if self._v2:
            self._queue_nr(struct.pack("<BH", CMD_SWJ_SEQ_NR, length) + payload)
        else:
            self._sock.sendall(struct.pack("<BH", CMD_SWJ_SEQ, length) + payload)
            if self._recv_exact(1) != b"\x00":
                raise exceptions.ProbeError("SWJ_SEQ failed")

    def reset(self) -> None:
        assert self._sock is not None
        self._sync_pipeline()
        self._sock.sendall(bytes([CMD_RESET, 2]))
        self._recv_exact(1)
        self._reset_asserted = False

    def assert_reset(self, asserted: bool) -> None:
        assert self._sock is not None
        self._sync_pipeline()
        self._sock.sendall(bytes([CMD_RESET, 1 if asserted else 0]))
        self._recv_exact(1)
        self._reset_asserted = asserted

    def is_reset_asserted(self) -> bool:
        return self._reset_asserted

    def _raw_read(self, req: int) -> int:
        assert self._sock is not None
        self._sync_pipeline()
        self._sock.sendall(struct.pack("<BBI", CMD_XFER, req, 0))
        ack, rval = struct.unpack("<BI", self._recv_exact(5))
        self._check_ack(ack, f"req=0x{req:02X}")
        return rval

    def _raw_write(self, req: int, wdata: int) -> None:
        assert self._sock is not None
        if self._v2:
            self._queue_nr(struct.pack("<BBI", CMD_XFER_WRITE_NR, req, wdata & 0xFFFFFFFF))
        else:
            self._sock.sendall(struct.pack("<BBI", CMD_XFER, req, wdata & 0xFFFFFFFF))
            ack, _ = struct.unpack("<BI", self._recv_exact(5))
            self._check_ack(ack, f"req=0x{req:02X}")

    def read_dp(self, addr: int, now: bool = True) -> Union[int, Callable[[], int]]:
        req = make_swd_req(0, 1, addr & 0x0C)
        val = self._raw_read(req)
        return val if now else (lambda v=val: v)

    def write_dp(self, addr: int, data: int) -> None:
        req = make_swd_req(0, 0, addr & 0x0C)
        self._raw_write(req, data)

    def read_ap(self, addr: int, now: bool = True) -> Union[int, Callable[[], int]]:
        vals = self.read_ap_multiple(addr, 1, now=True)
        val = vals[0]
        return val if now else (lambda v=val: v)

    def write_ap(self, addr: int, data: int) -> None:
        req = make_swd_req(1, 0, addr & 0x0C)
        self._raw_write(req, data)

    def read_ap_multiple(
        self, addr: int, count: int = 1, now: bool = True
    ) -> Union[Sequence[int], Callable[[], Sequence[int]]]:
        assert self._sock is not None
        self._sync_pipeline()
        req = make_swd_req(1, 1, addr & 0x0C)
        out = []
        rem = count
        while rem > 0:
            chunk = min(rem, self._max_block)
            self._sock.sendall(struct.pack("<BBH", CMD_READ_AP_BLOCK, req, chunk))
            ack, got = struct.unpack("<BH", self._recv_exact(3))
            if got > 0:
                raw = self._recv_exact(got * 4)
                out.extend(struct.unpack(f"<{got}I", raw))
            self._check_ack(ack, f"read_ap_block req=0x{req:02X}")
            rem -= chunk
        return out if now else (lambda r=out: r)

    def write_ap_multiple(self, addr: int, values: Sequence[int]) -> None:
        assert self._sock is not None
        req = make_swd_req(1, 0, addr & 0x0C)
        vals = list(values)
        idx = 0
        total = len(vals)
        while idx < total:
            chunk = vals[idx : idx + self._max_block]
            n = len(chunk)
            if self._v2:
                pkt = struct.pack(f"<BBH{n}I", CMD_WRITE_AP_BLOCK_NR, req, n, *(v & 0xFFFFFFFF for v in chunk))
                self._queue_nr(pkt)
                self._sync_pipeline()
            else:
                pkt = struct.pack(f"<BBH{n}I", CMD_WRITE_AP_BLOCK, req, n, *(v & 0xFFFFFFFF for v in chunk))
                self._sock.sendall(pkt)
                ack, done = struct.unpack("<BH", self._recv_exact(3))
                self._check_ack(ack, f"write_ap_block req=0x{req:02X} done={done}/{n}")
            idx += n


def main() -> None:
    fw_path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "demo", "mdk", "Objects", "rt1064.axf"
    )
    host = sys.argv[2] if len(sys.argv) > 2 else "10.126.5.29"
    port = int(sys.argv[3]) if len(sys.argv) > 3 else 8082
    delay_param = int(sys.argv[4]) if len(sys.argv) > 4 else 28

    if not os.path.isfile(fw_path):
        print(f"❌ 找不到固件文件: {fw_path}", file=sys.stderr)
        sys.exit(1)

    t0 = time.time()
    print(f">>> 连接 ESP32-S3 Wi-Fi SWD ({host}:{port}, delay={delay_param})...")
    probe = Esp32SwdProbe(host=host, port=port, delay_param=delay_param)
    probe.open()
    probe.reset()
    probe.close()
    time.sleep(0.25)

    session = Session(
        probe,
        options={
            "target_override": "mimxrt1064",
            "connect_mode": "halt",
            "reset_type": "sw",
            "auto_unlock": False,
        },
    )
    try:
        session.open()
        print(f">>> 已连接 RT1064 ({probe.description})，开始高速流水线烧录 {os.path.basename(fw_path)} ...")
        session.board.target.reset_and_halt()
        FileProgrammer(session, smart_flash=False).program(fw_path)
        print(">>> 烧录完成，硬件复位运行...")
        session.board.target.reset()
        print(f"✅ Wi-Fi 远程烧录成功！总耗时 {time.time() - t0:.2f}s")
    finally:
        try:
            session.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
