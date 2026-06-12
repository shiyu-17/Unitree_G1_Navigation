#!/usr/bin/env python3
"""RH56E2 register read/write helpers for high-level grasp scripts."""

from typing import Dict, Iterable, List

from rh56e2_modbus_probe import REG, ModbusTcpClient, fmt


def _to_regs(values: Iterable[int]) -> List[int]:
    regs = [int(v) for v in values]
    if not regs:
        raise ValueError("Register values cannot be empty.")
    for idx, value in enumerate(regs):
        if value < 0 or value > 0xFFFF:
            raise ValueError(f"Register value out of range at index {idx}: {value}")
    return regs


def write_registers(client: ModbusTcpClient, start_addr: int, values: Iterable[int]) -> None:
    regs = _to_regs(values)
    client.write_multiple_registers(start_addr, regs)


def read_state(client: ModbusTcpClient, label: str = "state") -> Dict[str, List[int]]:
    state = {
        "angleAct": client.read_holding_registers(REG["angleAct"], 6),
        "forceAct": client.read_holding_registers(REG["forceAct"], 6),
        "current": client.read_holding_registers(REG["current"], 6),
        "status": client.read_holding_registers(REG["status"], 6),
    }
    print(f"hand_{label}_angleAct: {fmt(state['angleAct'])}")
    print(f"hand_{label}_forceAct: {fmt(state['forceAct'])}")
    print(f"hand_{label}_current: {fmt(state['current'])}")
    print(f"hand_{label}_status: {fmt(state['status'])}")
    return state
