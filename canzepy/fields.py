"""Register definitions, loaded from CSV tables in CanZE's format.

Most tables in ``data/`` are copied unmodified from CanZE revision 4e6ed2f5,
the last one that supported the Kangoo ZE and Fluence ZE. The ``KANGOO*``
tables list what the KangooZE app reads, per traction battery. The parsing
and decoding rules follow CanZE's ``Fields.java``, ``Frames.java`` and
``Message.java``.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from dataclasses import field as dataclass_field
from importlib import resources

# Car bits of the "options" column (MainActivity.CAR_*).
CARS = {
    "fluence": 0x001,
    "zoe-q210": 0x002,
    "kangoo": 0x004,
    "zoe-r240": 0x020,
    "zoe-q90": 0x040,
    "zoe-r90": 0x080,
}
_FLUKAN = ("fluence", "kangoo")
_FLUKAN_ONLY = 0x005
_CAR_MASK = 0x0FF
_LBC_FRAME = 0x7BB

# Type bits of the "options" column (MainActivity.FIELD_TYPE_*).
_TYPE_MASK = 0x700
_TYPE_SIGNED = 0x100
_TYPE_STRING = 0x200

MAIN_TABLE = "main"
# Registers known from the KangooZE app; part of them depend on the traction battery.
KANGOO_TABLE = "kangoo"
BATTERIES = ("22", "33")  # kWh: AESC up to 2017, LG from 2017
# Tables holding one ECU's full diagnostic register list, plus FFC (all free frames).
ECU_TABLES = ("BCB", "CLIM", "CLUSTER", "EPS", "EVC", "FFC", "LBC", "PEB", "TCU", "UBP", "UCH", "UPA", "USM")
# Body ECUs the Kangoo-era CanZE had no table for: file prefix of the table current
# CanZE (revision e9554a60) has for the ZOE's ECU at the same address.
ZOE_TABLES = {"UCH": "zoe/UCH", "UPA": "zoe/Parking-Sonar", "USM": "zoe/USM"}
TABLES = (MAIN_TABLE, KANGOO_TABLE) + ECU_TABLES

# UDS/KWP services that only read: ReadDataByLocalIdentifier, ReadDataByIdentifier.
# The tables also list session control (10), clear DTC (14), write (2e) and
# others; those are never sent.
READ_SERVICES = ("21", "22")

DEFAULT_INTERVAL_MS = 100


@dataclass(frozen=True)
class Ecu:
    name: str
    mnemonic: str
    from_id: int  # CAN ID the ECU answers on
    to_id: int  # CAN ID the ECU listens on
    session_required: bool
    dtc_requests: tuple[str, ...] = ()  # hex requests that list its stored fault codes


@dataclass(frozen=True)
class Field:
    sid: str
    frame_id: int
    start: int  # first bit, counted from the MSB of the first byte
    end: int  # last bit, inclusive
    resolution: float
    offset: float  # subtracted BEFORE multiplying by the resolution
    decimals: int
    unit: str
    request_id: str  # hex, empty for a free frame
    response_id: str  # hex, empty for a free frame
    options: int
    name: str
    choices: dict[int, str] = dataclass_field(default_factory=dict, compare=False)

    @property
    def is_isotp(self) -> bool:
        return bool(self.response_id)

    @property
    def is_signed(self) -> bool:
        return self.options & _TYPE_MASK == _TYPE_SIGNED

    @property
    def is_string(self) -> bool:
        return self.options & _TYPE_MASK == _TYPE_STRING

    def decode(self, data: bytes):
        """Decode this field from a frame's payload.

        Returns a str for string fields, a float otherwise. The float is NaN
        when the car reports the value as unavailable (all bits set), and the
        result is None when the payload is too short to contain the field.
        """
        nbits = len(data) * 8
        if self.end >= nbits or self.end < self.start:
            return None
        width = self.end - self.start + 1
        raw = (int.from_bytes(data, "big") >> (nbits - 1 - self.end)) & ((1 << width) - 1)
        if self.is_string:
            return raw.to_bytes((width + 7) // 8, "big").decode("latin-1").strip("\x00 ")
        if width > 4 and raw == (1 << width) - 1:
            return math.nan
        if self.is_signed and raw >> (width - 1):
            raw -= 1 << width
        return (raw - self.offset) * self.resolution

    def choice(self, value) -> str | None:
        """Label of an enumerated value, if the table defines one."""
        if not self.choices or not isinstance(value, float) or math.isnan(value):
            return None
        return self.choices.get(round(value))


@dataclass
class Request:
    """One exchange with the car: a free frame to capture or a diagnostic query.

    All fields decoded from the same answer are grouped here, so each frame is
    only requested once.
    """

    frame_id: int
    request_id: str
    response_id: str
    interval_ms: int
    fields: list[Field]

    @property
    def is_isotp(self) -> bool:
        return bool(self.response_id)

    @property
    def rid(self) -> str:
        return f"{self.frame_id:03x}.{self.response_id}" if self.is_isotp else f"{self.frame_id:03x}"


def table_exists(filename: str) -> bool:
    return resources.files(__package__).joinpath("data", *filename.split("/")).is_file()


def read_rows(filename: str) -> Iterator[list[str]]:
    """Comma-separated tokens of each line of a data file, comments removed."""
    text = resources.files(__package__).joinpath("data", *filename.split("/")).read_text(encoding="utf-8")
    for line in text.splitlines():
        line = line.split("#", 1)[0]
        if line.strip():
            yield line.split(",")


def load_ecus() -> dict[int, Ecu]:
    """ECUs by the CAN ID they answer on."""
    ecus = {}
    for tokens in read_rows("_Ecus.csv"):
        if len(tokens) < 9:
            continue
        from_id = int(tokens[3], 16)
        if 0 < from_id < 0x800:  # skip ECUs off the diagnostic bus and CanZE's virtual ones
            ecus[from_id] = Ecu(
                name=tokens[0].strip(),
                mnemonic=tokens[5].strip(),
                from_id=from_id,
                to_id=int(tokens[4], 16),
                session_required=tokens[8].strip() == "1",
                dtc_requests=tuple(_derive_request_id(r.strip().lower()) for r in tokens[7].split(";") if r.strip()),
            )
    return ecus


def load_intervals(car: str) -> dict[int, int]:
    """Repeat interval in ms of each free frame."""
    column = 2 if car in _FLUKAN else 1
    intervals = {}
    for filename in ("FFC_Frames.csv", "_Frames.csv"):
        for tokens in read_rows(filename):
            if len(tokens) == 4:
                intervals[int(tokens[0], 16)] = int(tokens[column])
    return intervals


def _parse_choices(text: str) -> dict[int, str]:
    choices = {}
    for index, item in enumerate(filter(None, (i.strip() for i in text.split(";")))):
        key, sep, label = item.partition(":")
        if sep and key.strip().lstrip("-").isdigit():
            choices[int(key)] = label.strip()
        else:
            choices[index] = item
    return choices


def _derive_request_id(response_id: str) -> str:
    # A positive answer's service byte is the request's plus 0x40 (Frame.getRequestId).
    return f"{int(response_id[0], 16) - 4:x}{response_id[1:]}"


def _table_files(table: str, battery: str) -> list[str]:
    if table == MAIN_TABLE:
        return ["_Fields.csv"]
    if table == KANGOO_TABLE:
        return ["KANGOO_Fields.csv", f"KANGOO{battery}_Fields.csv"]
    return [f"{ZOE_TABLES.get(table, table)}_Fields.csv"]


def load_fields(table: str, car: str, battery: str = "33") -> list[Field]:
    """Fields of a table that apply to the given car and traction battery."""
    car_bit = CARS[car]
    fields = []
    for tokens in (t for filename in _table_files(table, battery) for t in read_rows(filename)):
        if len(tokens) < 11:
            continue
        options = int(tokens[10], 16)
        if not options & car_bit:
            continue
        frame_id = int(tokens[1], 16)
        if battery == "33" and frame_id == _LBC_FRAME and options & _CAR_MASK == _FLUKAN_ONLY:
            # CanZE's Fluence/Kangoo-only battery registers describe the AESC
            # battery's answers; the KangooZE app does not use them on an LG one.
            continue
        start = int(tokens[2])
        response_id = tokens[9].strip().lower()
        request_id = tokens[8].strip().lower()
        if response_id and not request_id:
            request_id = _derive_request_id(response_id)
        default_sid = f"{frame_id:x}.{response_id}.{start}" if response_id else f"{frame_id:x}.{start}"
        fields.append(
            Field(
                sid=tokens[0].strip().lower() or default_sid,
                frame_id=frame_id,
                start=start,
                end=int(tokens[3]),
                resolution=float(tokens[4]),
                offset=float(tokens[5]),
                decimals=int(tokens[6]),
                unit=tokens[7].strip(),
                request_id=request_id,
                response_id=response_id,
                options=options,
                name=tokens[11].strip() if len(tokens) > 11 else "",
                choices=_parse_choices(",".join(tokens[12:])),
            )
        )
    return fields


def is_readable(field: Field) -> bool:
    """True for free frames and for diagnostic queries that only read."""
    return not field.is_isotp or field.request_id[:2] in READ_SERVICES


def build_requests(fields: Iterable[Field], intervals: dict[int, int]) -> list[Request]:
    """Group fields by the frame that carries them, keeping table order."""
    requests: dict[tuple[int, str, str], Request] = {}
    for field in fields:
        key = (field.frame_id, field.request_id, field.response_id)
        request = requests.get(key)
        if request is None:
            request = requests[key] = Request(
                frame_id=field.frame_id,
                request_id=field.request_id,
                response_id=field.response_id,
                interval_ms=intervals.get(field.frame_id, DEFAULT_INTERVAL_MS),
                fields=[],
            )
        if field not in request.fields:
            request.fields.append(field)
    return list(requests.values())
