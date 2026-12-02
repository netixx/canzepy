"""Stored fault codes (DTCs), read and named as CanZE's ``DtcActivity`` does.

An ECU lists its faults in answer to ReadDTCInformation, sub-function
reportDTCByStatusMask (``1902`` plus a status mask). Each fault is 4 bytes: a
2 byte code, the failure type that tripped it, and status flags.
"""

from __future__ import annotations

from dataclasses import dataclass

from .fields import ZOE_TABLES, Ecu, read_rows, table_exists

# Mnemonics the Kangoo-era ECU list uses for ECUs whose only name table is a ZOE one.
_ZOE_ALIASES = {"BCM": "UCH"}

_SYSTEMS = ("P0", "P1", "P2", "P3", "C0", "C1", "C2", "C3", "B0", "B1", "B2", "B3", "U0", "U1", "U2", "U3")

STATUS_FLAGS = (
    (0x01, "test failed"),
    (0x02, "test failed this cycle"),
    (0x04, "pending"),
    (0x08, "confirmed"),
    (0x10, "not tested since clear"),
    (0x20, "failed since clear"),
    (0x40, "not tested this cycle"),
    (0x80, "warning light requested"),
)
# "I know this code but its test never ran": CanZE does not report these.
NEVER_TESTED = (0x10, 0x50)


@dataclass(frozen=True)
class Fault:
    code: str  # 6 hex digits: 2 byte code, 1 byte failure type
    status: int

    @property
    def display(self) -> str:
        """The code as workshops write it, e.g. B1212-15."""
        return f"{_SYSTEMS[int(self.code[0], 16)]}{self.code[1:4]}-{self.code[4:]}"

    @property
    def flags(self) -> list[str]:
        return [label for bit, label in STATUS_FLAGS if self.status & bit]

    @property
    def never_tested(self) -> bool:
        return self.status in NEVER_TESTED


def parse_faults(data: bytes) -> list[Fault]:
    """Faults listed in a positive answer to a 1902 request."""
    if data[:2] != b"\x59\x02" or len(data) < 3:
        raise ValueError(f"unexpected answer {data.hex()}")
    records = data[3:]  # after service, sub-function and the ECU's supported status mask
    return [
        Fault(records[i : i + 3].hex().upper(), records[i + 3]) for i in range(0, len(records) - len(records) % 4, 4)
    ]


def _pairs(filename: str) -> dict[str, str]:
    pairs = {}
    for tokens in read_rows(filename):
        if len(tokens) >= 2:
            pairs[tokens[0].strip().upper()] = ",".join(tokens[1:]).strip().strip('"')
    return pairs


class FaultNames:
    """Names of an ECU's fault codes and failure types."""

    def __init__(self, ecu: Ecu):
        table = _ZOE_ALIASES.get(ecu.mnemonic, ecu.mnemonic)
        prefix = table if table_exists(f"{table}_Dtcs.csv") else ZOE_TABLES.get(table)
        # Tables written for the ZOE's ECU at this address: its codes may mean something else on a Kangoo.
        self.from_zoe = prefix is not None and prefix.startswith("zoe/")
        self.codes = _pairs(f"{prefix}_Dtcs.csv") if prefix else {}
        self.failures = _pairs(f"{prefix}_Tests.csv") if prefix else {}
        self.generic = _pairs("_Dtcs.csv")  # a few full 6 digit codes valid on any ECU

    def describe(self, fault: Fault) -> tuple[str | None, str | None]:
        """Name of the code and of the failure type, each None when unknown."""
        name = self.codes.get(fault.code[:4])
        if name is not None and self.from_zoe:
            name += " (ZOE name)"
        return name or self.generic.get(fault.code), self.failures.get(fault.code[4:])
