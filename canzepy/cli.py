"""Command line: query every known register of the car once and print the values."""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import re
import sys
import time
from collections.abc import Iterator

from . import __version__
from .dtc import FaultNames, parse_faults
from .elm327 import Elm327, ElmError
from .fields import (
    BATTERIES,
    CARS,
    ECU_TABLES,
    KANGOO_TABLE,
    MAIN_TABLE,
    TABLES,
    Ecu,
    Field,
    Request,
    build_requests,
    is_readable,
    load_ecus,
    load_fields,
    load_intervals,
)

DEFAULT_PORT = "/dev/rfcomm0"
PORT_ENV = "CANZEPY_PORT"

# Extended diagnostic session, as opened by CanZE before dumping an ECU that
# needs one, and the "tester present" that keeps it alive.
START_SESSION = "10c0"
TESTER_PRESENT = "3e01"
KEEPALIVE_SECONDS = 1.5


def parse_args(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="canzepy",
        description="Enumerate the values of a Renault Kangoo ZE through an ELM327 dongle, "
        "using the register tables of the CanZE Android app.",
    )
    parser.add_argument(
        "-p",
        "--port",
        default=os.environ.get(PORT_ENV, DEFAULT_PORT),
        help=f"serial port of the dongle (default: ${PORT_ENV} or {DEFAULT_PORT})",
    )
    parser.add_argument("-b", "--baudrate", type=int, default=38400, help="ignored by rfcomm ports (default: 38400)")
    parser.add_argument(
        "-t",
        "--table",
        action="append",
        choices=TABLES + ("all",),
        metavar="TABLE",
        help=f"register table to enumerate, repeatable: {MAIN_TABLE} (CanZE's curated list), "
        f"{KANGOO_TABLE} (what the KangooZE app reads), one ECU's full list "
        f"({', '.join(ECU_TABLES)}; FFC is every free frame) or all (default: {MAIN_TABLE} and {KANGOO_TABLE})",
    )
    parser.add_argument(
        "--battery",
        choices=BATTERIES,
        default="33",
        help="traction battery in kWh, selects its registers in the kangoo table: "
        "22 (AESC, up to 2017) or 33 (LG, from 2017) (default: 33)",
    )
    parser.add_argument("--car", choices=sorted(CARS), default="kangoo", help="car model (default: kangoo)")
    parser.add_argument("-f", "--filter", metavar="REGEX", help="only fields whose SID or name matches")
    parser.add_argument(
        "--kind",
        choices=("all", "free", "diag"),
        default="all",
        help="free: only frames the car broadcasts; diag: only diagnostic queries (default: all)",
    )
    parser.add_argument(
        "--dtc",
        action="store_true",
        help="read the fault codes stored in every ECU instead of the register values",
    )
    parser.add_argument("--no-session", action="store_true", help="never open a diagnostic session on an ECU")
    parser.add_argument("--timeout", type=float, default=3.0, help="seconds to wait for an answer (default: 3)")
    parser.add_argument("--format", choices=("text", "json"), default="text", help="output format (default: text)")
    parser.add_argument(
        "-l",
        "--list",
        action="store_true",
        help="list the selected registers, or with --dtc the ECUs, without connecting",
    )
    parser.add_argument("-v", "--verbose", action="store_true", help="log the dialogue with the dongle to stderr")
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    return parser.parse_args(argv)


def select_fields(tables: list[str], car: str, battery: str, pattern: str | None, kind: str) -> list[Field]:
    if "all" in tables:
        tables = list(TABLES)
    regex = re.compile(pattern, re.IGNORECASE) if pattern else None
    fields: list[Field] = []
    for table in dict.fromkeys(tables):
        for field in load_fields(table, car, battery):
            if not is_readable(field):
                continue
            if kind == "free" and field.is_isotp or kind == "diag" and not field.is_isotp:
                continue
            if regex and not (regex.search(field.sid) or regex.search(field.name)):
                continue
            fields.append(field)
    return fields


def format_value(field: Field, value: float | str | None) -> str:
    if value is None:
        return "short answer"
    if isinstance(value, str):
        return value
    if math.isnan(value):
        return "n/a"
    label = field.choice(value)
    number = f"{value:.{max(field.decimals, 0)}f}"
    return f"{label} ({number})" if label else number


def print_listing(requests: list[Request]) -> None:
    for request in requests:
        source = f"query {request.request_id}" if request.is_isotp else f"free frame, {request.interval_ms} ms"
        for field in request.fields:
            print(f"{field.sid:<22} bits {field.start:>4}-{field.end:<4} {field.unit:<8} {field.name}  [{source}]")


class Poller:
    """Runs requests against the car, opening diagnostic sessions where needed."""

    def __init__(self, elm: Elm327, ecus: dict[int, Ecu], use_sessions: bool):
        self.elm = elm
        self.ecus = ecus
        self.use_sessions = use_sessions
        self._sessions: dict[int, float | None] = {}  # ECU -> last keepalive, None if refused

    def keep_session(self, ecu: Ecu) -> None:
        now = time.monotonic()
        if ecu.from_id not in self._sessions:
            try:
                self.elm.request_isotp(ecu.to_id, ecu.from_id, START_SESSION)
                self._sessions[ecu.from_id] = now
            except ElmError as e:
                self._sessions[ecu.from_id] = None
                print(f"{ecu.mnemonic}: cannot open a diagnostic session: {e}", file=sys.stderr)
            return
        last = self._sessions[ecu.from_id]
        if last is not None and now - last > KEEPALIVE_SECONDS:
            self._sessions[ecu.from_id] = now
            try:
                self.elm.request_isotp(ecu.to_id, ecu.from_id, TESTER_PRESENT)
            except ElmError as e:
                logging.getLogger(__name__).debug("tester present failed: %s", e)

    def fetch(self, request: Request) -> bytes:
        if not request.is_isotp:
            return self.elm.request_free_frame(request.frame_id, request.interval_ms)
        ecu = self.ecus.get(request.frame_id)
        if ecu is None:
            raise ElmError(f"no ECU answers on {request.frame_id:03x}")
        if self.use_sessions and ecu.session_required:
            self.keep_session(ecu)
        data = self.elm.request_isotp(ecu.to_id, ecu.from_id, request.request_id)
        if not data.hex().startswith(request.response_id):
            raise ElmError(f"unexpected answer {data.hex()}")
        return data

    def run(self, requests: list[Request]) -> Iterator[tuple[Request, bytes | None, str | None]]:
        for request in requests:
            try:
                yield request, self.fetch(request), None
            except ElmError as e:
                yield request, None, str(e)


def read_values(elm: Elm327, args: argparse.Namespace, requests: list[Request], use_sessions: bool) -> tuple:
    """Request every frame once and print its fields; return (results, summary, success)."""
    print(f"{len(requests)} frames to request", file=sys.stderr)
    results = []
    answered = 0
    try:
        for request, data, error in Poller(elm, load_ecus(), use_sessions).run(requests):
            if data is None:
                results.append({"frame": request.rid, "error": error})
                if args.format == "text":
                    print(f"{request.rid:<22} ERROR {error}", file=sys.stderr)
                continue
            answered += 1
            for field in request.fields:
                value = field.decode(data)
                text = format_value(field, value)
                number = value if isinstance(value, float) and not math.isnan(value) else None
                results.append(
                    {"sid": field.sid, "name": field.name, "value": number, "text": text, "unit": field.unit}
                )
                if args.format == "text":
                    print(f"{field.sid:<22} {text:>14} {field.unit:<8} {field.name}", flush=True)
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
    return results, f"{answered} of {len(requests)} frames answered", answered > 0


def read_faults(elm: Elm327, args: argparse.Namespace, ecus: list[Ecu]) -> tuple:
    """Ask every ECU for its stored fault codes and print them; return (results, summary, success)."""
    poller = Poller(elm, {}, not args.no_session)
    results = []
    answered = total = 0
    try:
        for ecu in ecus:
            names = FaultNames(ecu)
            faults, errors = {}, []
            if poller.use_sessions and ecu.session_required:
                poller.keep_session(ecu)
            for request in ecu.dtc_requests:
                try:
                    for fault in parse_faults(elm.request_isotp(ecu.to_id, ecu.from_id, request)):
                        faults.setdefault(fault.code, fault)
                except (ElmError, ValueError) as e:
                    errors.append(str(e))
            entry = {"ecu": ecu.mnemonic, "name": ecu.name, "faults": []}
            results.append(entry)
            if len(errors) == len(ecu.dtc_requests):
                entry["error"] = "; ".join(dict.fromkeys(errors))
                if args.format == "text":
                    print(f"{ecu.mnemonic:<8} {ecu.name}: no answer ({entry['error']})", flush=True)
                continue
            answered += 1
            reported = [f for f in faults.values() if not f.never_tested]
            total += len(reported)
            entry["never_tested"] = len(faults) - len(reported)
            if args.format == "text":
                count = f"{len(reported)} fault code{'s' * (len(reported) != 1)}" if reported else "no fault code"
                print(f"{ecu.mnemonic:<8} {ecu.name}: {count} ({entry['never_tested']} never tested)", flush=True)
            for fault in reported:
                name, failure = names.describe(fault)
                entry["faults"].append(
                    {"code": fault.code, "display": fault.display, "name": name, "failure": failure}
                    | {"status": fault.status, "flags": fault.flags}
                )
                if args.format == "text":
                    text = " / ".join(filter(None, (name or "unknown code", failure)))
                    print(f"    {fault.display:<9} {fault.code}  {text}  [{', '.join(fault.flags)}]", flush=True)
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
    return results, f"{total} fault code(s) stored, {answered} of {len(ecus)} ECUs answered", answered > 0


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.WARNING, format="%(message)s", stream=sys.stderr
    )
    if args.dtc:
        ecus = [ecu for ecu in load_ecus().values() if ecu.dtc_requests]
        if args.list:
            for ecu in ecus:
                print(
                    f"{ecu.mnemonic:<8} {ecu.to_id:03x}/{ecu.from_id:03x}  {', '.join(ecu.dtc_requests):<15} {ecu.name}"
                )
            return 0
    else:
        tables = args.table or [MAIN_TABLE, KANGOO_TABLE]
        try:
            fields = select_fields(tables, args.car, args.battery, args.filter, args.kind)
        except re.error as e:
            print(f"invalid --filter: {e}", file=sys.stderr)
            return 2
        requests = build_requests(fields, load_intervals(args.car))
        if not requests:
            print("no register matches the selection", file=sys.stderr)
            return 2
        if args.list:
            print_listing(requests)
            return 0
        # CanZE only opens sessions when dumping a single ECU's table.
        use_sessions = not args.no_session and any(t in ECU_TABLES or t == "all" for t in tables)

    try:
        elm = Elm327.open(args.port, args.baudrate, args.timeout)
    except ElmError as e:
        print(e, file=sys.stderr)
        return 1
    try:
        print(f"{elm.init()} on {args.port}", file=sys.stderr)
        if args.dtc:
            results, summary, success = read_faults(elm, args, ecus)
        else:
            results, summary, success = read_values(elm, args, requests, use_sessions)
    except ElmError as e:
        print(f"ELM327: {e}", file=sys.stderr)
        return 1
    finally:
        elm.close()
    if args.format == "json":
        json.dump(results, sys.stdout, indent=1, ensure_ascii=False)
        print()
    print(summary, file=sys.stderr)
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
