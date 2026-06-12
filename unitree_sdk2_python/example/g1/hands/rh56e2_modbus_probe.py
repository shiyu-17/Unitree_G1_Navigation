#!/usr/bin/env python3
"""Minimal RH56E2 Modbus TCP helpers used by G1 example scripts."""

import socket
import struct
from typing import Iterable, List


REG = {
    "defaultSpeedSet": 1032,
    "defaultForceSet": 1044,
    "posSet": 1474,
    "angleSet": 1486,
    "forceSet": 1498,
    "speedSet": 1522,
    "posAct": 1534,
    "angleAct": 1546,
    "forceAct": 1582,
    "current": 1594,
    "error": 1606,
    "status": 1612,
}


def fmt(values: Iterable[int]) -> str:
    return "[" + ", ".join(str(int(v)) for v in values) + "]"


class ModbusTcpError(RuntimeError):
    """Raised when Modbus TCP communication fails."""


class ModbusTcpClient:
    def __init__(self, host: str, port: int = 6000, timeout: float = 2.0, unit_id: int = 1):
        self.host = host
        self.port = int(port)
        self.timeout = float(timeout)
        self.unit_id = int(unit_id) & 0xFF
        self._sock = None
        self._transaction_id = 0

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def connect(self) -> None:
        if self._sock is not None:
            return
        self._sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self._sock.settimeout(self.timeout)

    def close(self) -> None:
        if self._sock is None:
            return
        try:
            self._sock.close()
        finally:
            self._sock = None

    def _next_transaction_id(self) -> int:
        self._transaction_id = (self._transaction_id + 1) & 0xFFFF
        if self._transaction_id == 0:
            self._transaction_id = 1
        return self._transaction_id

    def _recv_exact(self, length: int) -> bytes:
        if self._sock is None:
            raise ModbusTcpError("Socket is not connected.")
        data = bytearray()
        while len(data) < length:
            chunk = self._sock.recv(length - len(data))
            if not chunk:
                raise ModbusTcpError("Socket closed while receiving response.")
            data.extend(chunk)
        return bytes(data)

    def _request(self, function_code: int, payload: bytes) -> bytes:
        if self._sock is None:
            raise ModbusTcpError("Socket is not connected.")

        transaction_id = self._next_transaction_id()
        protocol_id = 0
        length = 2 + len(payload)  # unit id + function code + payload
        header = struct.pack(">HHHB", transaction_id, protocol_id, length, self.unit_id)
        frame = header + bytes([function_code]) + payload
        self._sock.sendall(frame)

        response_header = self._recv_exact(7)
        rx_tid, rx_protocol, rx_length, rx_unit = struct.unpack(">HHHB", response_header)
        if rx_tid != transaction_id:
            raise ModbusTcpError(f"Transaction mismatch: tx={transaction_id}, rx={rx_tid}")
        if rx_protocol != 0:
            raise ModbusTcpError(f"Invalid protocol id: {rx_protocol}")
        if rx_unit != self.unit_id:
            raise ModbusTcpError(f"Unit id mismatch: tx={self.unit_id}, rx={rx_unit}")
        if rx_length < 2:
            raise ModbusTcpError(f"Invalid response length: {rx_length}")

        pdu = self._recv_exact(rx_length - 1)  # minus unit id (already consumed in header)
        rx_fc = pdu[0]
        if rx_fc == (function_code | 0x80):
            code = pdu[1] if len(pdu) > 1 else -1
            raise ModbusTcpError(f"Modbus exception response: function=0x{function_code:02X}, code={code}")
        if rx_fc != function_code:
            raise ModbusTcpError(f"Function mismatch: tx=0x{function_code:02X}, rx=0x{rx_fc:02X}")

        return pdu[1:]

    def read_holding_registers(self, address: int, count: int) -> List[int]:
        if count <= 0:
            raise ValueError("count must be positive")
        payload = struct.pack(">HH", int(address) & 0xFFFF, int(count) & 0xFFFF)
        body = self._request(0x03, payload)
        expected_bytes = count * 2
        if not body:
            raise ModbusTcpError("Empty response for read_holding_registers.")
        byte_count = body[0]
        raw = body[1:]
        if byte_count != expected_bytes or len(raw) != expected_bytes:
            raise ModbusTcpError(
                f"Invalid register payload length: byte_count={byte_count}, expected={expected_bytes}, got={len(raw)}"
            )
        return list(struct.unpack(">" + ("H" * count), raw))

    def write_single_register(self, address: int, value: int) -> None:
        payload = struct.pack(">HH", int(address) & 0xFFFF, int(value) & 0xFFFF)
        body = self._request(0x06, payload)
        if len(body) != 4:
            raise ModbusTcpError(f"Invalid response for write_single_register: {len(body)} bytes")

    def write_multiple_registers(self, address: int, values: Iterable[int]) -> None:
        regs = [int(v) & 0xFFFF for v in values]
        if not regs:
            raise ValueError("values must not be empty")
        count = len(regs)
        data = struct.pack(">" + ("H" * count), *regs)
        payload = struct.pack(">HHB", int(address) & 0xFFFF, count & 0xFFFF, len(data) & 0xFF) + data
        body = self._request(0x10, payload)
        if len(body) != 4:
            raise ModbusTcpError(f"Invalid response for write_multiple_registers: {len(body)} bytes")
