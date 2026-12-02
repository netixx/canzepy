import contextlib
import io
import json
import math
import unittest
from unittest import mock

from canzepy import cli
from canzepy.dtc import FaultNames, parse_faults
from canzepy.elm327 import Elm327, ElmError
from canzepy.fields import MAIN_TABLE, Field, build_requests, is_readable, load_ecus, load_fields, load_intervals


def isotp_frames(payload: bytes) -> list[str]:
    """Raw CAN frames, as an ELM327 prints them, carrying an ISO-TP payload."""
    if len(payload) <= 7:
        return [f"{len(payload):02X}{payload.hex().upper()}"]
    lines = [f"1{len(payload):03X}{payload[:6].hex().upper()}"]
    rest = payload[6:]
    for index in range(0, len(rest), 7):
        lines.append(f"2{(index // 7 + 1) & 0xF:X}{rest[index : index + 7].hex().upper()}")
    return lines


class FakeDongle:
    """A pyserial-like ELM327 plugged into a pretend car."""

    def __init__(self, free_frames=None, answers=None):
        self.free_frames = free_frames or {}  # CAN ID -> data
        self.answers = answers or {}  # (ECU request CAN ID, request hex) -> list of answer lines
        self.sent = []  # (header, request hex) of every diagnostic request
        self.commands = []
        self.echo = True
        self.header = None
        self.filter = None
        self.monitoring = False
        self._pending = ""
        self._out = bytearray()

    @property
    def in_waiting(self):
        return len(self._out)

    def read(self, size=1):
        data = bytes(self._out[:size])
        del self._out[:size]
        return data

    def close(self):
        pass

    def write(self, data):
        for char in data.decode("ascii"):
            if self.monitoring:
                self.monitoring = False
                self._out += b"STOPPED\r\r>"
            elif char == "\r":
                command, self._pending = self._pending, ""
                self._run(command)
            else:
                self._pending += char

    def _run(self, command):
        self.commands.append(command)
        if self.echo:
            self._out += command.encode() + b"\r"
        answer = self._answer(command.lower())
        if answer is not None:  # None: busy, no prompt until interrupted
            self._out += answer.encode() + b"\r\r>"

    def _answer(self, command):
        if command in ("atws", "atz"):
            self.echo = True
            return "\r\rELM327 v1.5"
        if command == "atma":
            self.monitoring = True
            if self.filter in self.free_frames:
                self._out += self.free_frames[self.filter].hex().upper().encode() + b"\r"
            return None
        if command.startswith("at"):
            if command == "ate0":
                self.echo = False
            elif command.startswith("atsh"):
                self.header = int(command[4:], 16)
            elif command.startswith("atcra"):
                self.filter = int(command[5:], 16)
            elif command == "atar":
                self.filter = None
            return "OK"
        try:
            frame = bytes.fromhex(command)
        except ValueError:
            return "?"
        request = frame[1 : 1 + frame[0]].hex()
        self.sent.append((self.header, request))
        return "\r".join(self.answers.get((self.header, request), ["NO DATA"]))


def kangoo():
    battery = bytearray(30)
    battery[:2] = b"\x61\x03"
    battery[7:9] = (2).to_bytes(2, "big")  # mean battery compartment temp, x10
    return FakeDongle(
        free_frames={0x5DA: bytes.fromhex("3C00000000000000")},  # water temperature, +40
        answers={
            (0x7E4, "222002"): isotp_frames(bytes.fromhex("6220020018")),  # SOC
            (0x79B, "2103"): isotp_frames(bytes(battery)),
            (0x75A, "223018"): ["037F2278", *isotp_frames(bytes.fromhex("6230180A00"))],  # pending first
            (0x75A, "22302b"): isotp_frames(bytes.fromhex("7F2231")),
            (0x792, "10c0"): isotp_frames(bytes.fromhex("50C0")),
            (0x792, "3e01"): isotp_frames(bytes.fromhex("7E01")),
        },
    )


def run_cli(dongle, *argv):
    out, err = io.StringIO(), io.StringIO()
    with (
        mock.patch.object(Elm327, "open", classmethod(lambda cls, port, baudrate, timeout: cls(dongle, 1.0))),
        contextlib.redirect_stdout(out),
        contextlib.redirect_stderr(err),
    ):
        code = cli.main(list(argv))
    return code, out.getvalue(), err.getvalue()


class TablesTest(unittest.TestCase):
    def test_kangoo_selection(self):
        fields = load_fields(MAIN_TABLE, "kangoo")
        sids = {f.sid for f in fields}
        self.assertGreater(len(fields), 300)
        self.assertIn("764.6121.8", sids)  # Fluence/Kangoo only
        self.assertNotIn("7bb.6104.32", {f.sid for f in fields if f.name == "Cell 1 Temperature"})  # ZOE only

    def test_request_ids(self):
        fields = {f.sid: f for f in load_fields(MAIN_TABLE, "kangoo")}
        self.assertEqual(fields["7ec.622002.24"].request_id, "222002")
        self.assertEqual(fields["7bb.6141.16"].request_id, "2141")
        self.assertEqual(fields["5da.0"].request_id, "")

    def test_only_read_services_are_readable(self):
        services = {f.request_id[:2] for f in load_fields("LBC", "kangoo") if f.is_isotp}
        self.assertIn("14", services)  # the table does list "clear DTC"
        readable = {f.request_id[:2] for f in load_fields("LBC", "kangoo") if f.is_isotp and is_readable(f)}
        self.assertEqual(readable, {"21", "22"})

    def test_requests_group_fields_per_frame(self):
        fields = [f for f in load_fields(MAIN_TABLE, "kangoo") if f.response_id == "6141"]
        requests = build_requests(fields, load_intervals("kangoo"))
        self.assertEqual(len(requests), 1)
        self.assertEqual(len(requests[0].fields), len(fields))

    def test_ecu_addresses(self):
        ecus = load_ecus()
        self.assertEqual(ecus[0x7BB].to_id, 0x79B)
        self.assertTrue(ecus[0x793].session_required)
        self.assertNotIn(0x800, ecus)


class KangooTableTest(unittest.TestCase):
    def sids(self, battery):
        return {f.sid for f in load_fields("kangoo", "kangoo", battery)}

    def test_battery_selects_layout(self):
        lg, aesc = self.sids("33"), self.sids("22")
        self.assertIn("7bb.6104.592", lg)  # minimum battery temperature, LG only
        self.assertNotIn("7bb.6104.592", aesc)
        self.assertIn("7bb.6101.176", lg)  # input power sits 16 bits further on AESC
        self.assertIn("7bb.6101.192", aesc)
        self.assertIn("7ec.623347.24", lg & aesc)

    def test_aesc_layout_is_dropped_for_the_lg_battery(self):
        def names(battery):
            return {f.name for f in load_fields(MAIN_TABLE, "kangoo", battery)}

        self.assertIn("Mean battery compartment temp", names("22"))
        self.assertNotIn("Mean battery compartment temp", names("33"))
        self.assertIn("IH_InCarTemp", names("33"))  # other Fluence/Kangoo-only registers stay

    def test_only_for_the_kangoo(self):
        self.assertEqual(load_fields("kangoo", "zoe-q210"), [])

    def test_adds_to_the_main_table(self):
        main = {(f.frame_id, f.request_id, f.start, f.end) for f in load_fields(MAIN_TABLE, "kangoo")}
        for battery in ("22", "33"):
            for field in load_fields("kangoo", "kangoo", battery):
                self.assertNotIn((field.frame_id, field.request_id, field.start, field.end), main, field.sid)
            self.assertTrue(all(is_readable(f) for f in load_fields("kangoo", "kangoo", battery)))

    def test_long_answer_of_the_lg_battery(self):
        answer = bytearray(83)  # 12 CAN frames
        answer[:2] = b"\x61\x04"
        answer[74:77] = bytes([40 + 18, 40 + 20, 40 + 23])
        dongle = FakeDongle(answers={(0x79B, "2104"): isotp_frames(bytes(answer))})
        code, out, _ = run_cli(dongle, "--table", "kangoo", "--filter", r"^7bb\.6104")
        self.assertEqual(code, 0)
        values = {line.split()[0]: line.split()[1] for line in out.splitlines()}
        self.assertEqual(values, {"7bb.6104.592": "18", "7bb.6104.608": "23"})


class FaultCodeTest(unittest.TestCase):
    def car(self):
        return FakeDongle(
            answers={
                # low beam LH circuit open, confirmed; high beam LH never tested
                (0x74D, "1902ff"): isotp_frames(bytes.fromhex("5902ff9212130992181350")),
                (0x7E4, "1902af"): isotp_frames(bytes.fromhex("5902af")),
                (0x792, "10c0"): isotp_frames(bytes.fromhex("50c0")),
                (0x792, "1902ff"): isotp_frames(bytes.fromhex("7f1911")),
            }
        )

    def test_parse(self):
        (fault,) = parse_faults(bytes.fromhex("5902ff92121309"))
        self.assertEqual((fault.code, fault.display, fault.status), ("921213", "B1212-13", 0x09))
        self.assertEqual(fault.flags, ["test failed", "confirmed"])
        self.assertEqual(parse_faults(bytes.fromhex("5902ff")), [])
        with self.assertRaises(ValueError):
            parse_faults(bytes.fromhex("7f1911"))

    def test_names(self):
        ecus = {e.mnemonic: e for e in load_ecus().values()}
        fault = parse_faults(bytes.fromhex("5902ff92121309"))[0]
        self.assertEqual(FaultNames(ecus["USM"]).describe(fault)[0], "Low beam LH (ZOE name)")
        self.assertTrue(FaultNames(ecus["BCM"]).from_zoe)
        self.assertFalse(FaultNames(ecus["EVC"]).from_zoe)
        self.assertTrue(FaultNames(ecus["EVC"]).codes)
        self.assertEqual(FaultNames(ecus["ESC"]).describe(fault), (None, None))

    def test_read_all_ecus(self):
        dongle = self.car()
        code, out, err = run_cli(dongle, "--dtc")
        self.assertEqual(code, 0)
        self.assertRegex(out, r"USM +U Safety Module: 1 fault code \(1 never tested\)")
        self.assertRegex(out, r"B1212-13 +921213 +Low beam LH \(ZOE name\).*\[test failed, confirmed\]")
        self.assertNotIn("B1218", out)
        self.assertRegex(out, r"EVC +Electric Vehicle Controller: no fault code")
        self.assertRegex(out, r"ESC +.*no answer \(no data\)")
        self.assertIn("1 fault code(s) stored, 2 of 15 ECUs answered", err)
        # only fault-code reads, plus the session the charger needs
        self.assertEqual({r[:4] for h, r in dongle.sent if (h, r) != (0x792, "10c0")}, {"1902"})

    def test_json(self):
        code, out, _ = run_cli(self.car(), "--dtc", "--format", "json")
        self.assertEqual(code, 0)
        usm = next(e for e in json.loads(out) if e["ecu"] == "USM")
        self.assertEqual(usm["faults"][0]["display"], "B1212-13")
        self.assertEqual(usm["never_tested"], 1)

    def test_list_does_not_connect(self):
        with mock.patch.object(Elm327, "open", side_effect=AssertionError("connected")):
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(cli.main(["--dtc", "--list"]), 0)
        self.assertRegex(out.getvalue(), r"USM +74d/76d +1902ff")


class BodyEcuTableTest(unittest.TestCase):
    def test_zoe_tables_load(self):
        for table, frame in (("USM", 0x76D), ("UCH", 0x765), ("UPA", 0x76E)):
            fields = [f for f in load_fields(table, "kangoo") if is_readable(f)]
            self.assertTrue(fields, table)
            self.assertEqual({f.frame_id for f in fields}, {frame})
            self.assertLessEqual({f.request_id[:2] for f in fields}, {"21", "22"})


class DecodeTest(unittest.TestCase):
    def field(self, start, end, resolution=1.0, offset=0.0, options=0xFF, choices=None):
        return Field("x", 0x7EC, start, end, resolution, offset, 0, "", "22", "62", options, "x", choices or {})

    def test_offset_applies_before_resolution(self):
        self.assertEqual(self.field(8, 15, 0.5, 40).decode(b"\x00\x3c"), 10.0)

    def test_unaligned_bits(self):
        self.assertEqual(self.field(5, 7).decode(b"\xfd"), 5.0)

    def test_all_ones_means_unavailable(self):
        self.assertTrue(math.isnan(self.field(0, 7).decode(b"\xff")))
        self.assertEqual(self.field(0, 3).decode(b"\xff"), 15.0)  # too narrow to tell

    def test_signed(self):
        self.assertEqual(self.field(0, 7, options=0x1FF).decode(b"\xfe"), -2.0)

    def test_string(self):
        self.assertEqual(self.field(8, 31, options=0x2FF).decode(b"\x61ABC"), "ABC")

    def test_short_answer(self):
        self.assertIsNone(self.field(8, 23).decode(b"\x00\x01"))

    def test_choice(self):
        field = self.field(0, 7, choices={1: "AC mono"})
        self.assertEqual(cli.format_value(field, field.decode(b"\x01")), "AC mono (1)")


class Elm327Test(unittest.TestCase):
    def setUp(self):
        self.dongle = kangoo()
        self.elm = Elm327(self.dongle, timeout=1.0)
        self.elm.init()

    def test_init_sequence(self):
        self.assertEqual(self.elm.version, "ELM327 v1.5")
        self.assertEqual(self.dongle.commands[-10:], [
            "ate0", "ats0", "ath0", "atl0", "atal", "atcaf0", "atfcsh77b", "atfcsd300000", "atfcsm1", "atsp6",
        ])  # fmt: skip

    def test_single_frame_answer(self):
        self.assertEqual(self.elm.request_isotp(0x7E4, 0x7EC, "222002").hex(), "6220020018")
        self.assertEqual(self.dongle.commands[-4:], ["atsh7e4", "atcra7ec", "atfcsh7e4", "03222002"])

    def test_multi_frame_answer(self):
        data = self.elm.request_isotp(0x79B, 0x7BB, "2103")
        self.assertEqual(len(data), 30)
        self.assertEqual(data[:2], b"\x61\x03")

    def test_ecu_is_addressed_once(self):
        self.elm.request_isotp(0x7E4, 0x7EC, "222002")
        self.elm.request_isotp(0x7E4, 0x7EC, "222002")
        self.assertEqual(self.dongle.commands.count("atsh7e4"), 1)

    def test_response_pending_is_skipped(self):
        self.assertEqual(self.elm.request_isotp(0x75A, 0x77E, "223018").hex(), "6230180a00")

    def test_negative_response(self):
        with self.assertRaisesRegex(ElmError, "request out of range"):
            self.elm.request_isotp(0x75A, 0x77E, "22302b")

    def test_no_data(self):
        with self.assertRaisesRegex(ElmError, "no data"):
            self.elm.request_isotp(0x7E4, 0x7EC, "22ffff")

    def test_free_frame(self):
        self.assertEqual(self.elm.request_free_frame(0x5DA, 100).hex(), "3c00000000000000")
        self.assertEqual(self.dongle.commands[-2:], ["atcra5da", "atma"])
        # the filter is dropped and the ECU addressed again before the next query
        self.elm.request_isotp(0x7E4, 0x7EC, "222002")
        self.assertEqual(self.dongle.commands[-5:], ["atar", "atsh7e4", "atcra7ec", "atfcsh7e4", "03222002"])

    def test_missing_free_frame(self):
        with self.assertRaisesRegex(ElmError, "no data"):
            self.elm.request_free_frame(0x123, 100)
        self.assertEqual(self.elm.request_free_frame(0x5DA, 100).hex(), "3c00000000000000")


class CliTest(unittest.TestCase):
    def test_enumerate(self):
        code, out, err = run_cli(
            kangoo(), "--filter", r"^(7ec\.622002|7bb\.6103\.56|5da\.0|77e\.6230)", "--battery", "22"
        )
        self.assertEqual(code, 0)
        lines = {line.split()[0]: line.split()[1] for line in out.splitlines()}
        self.assertEqual(lines["5da.0"], "20")
        self.assertEqual(lines["7ec.622002.24"], "50.00")
        self.assertEqual(lines["7bb.6103.56"], "20")
        self.assertEqual(lines["77e.623018.24"], "40.00")
        self.assertIn("77e.62302b", err)
        self.assertIn("request out of range", err)

    def test_json(self):
        code, out, _ = run_cli(kangoo(), "--format", "json", "--filter", r"^7ec\.622002")
        self.assertEqual(code, 0)
        (result,) = json.loads(out)
        self.assertAlmostEqual(result.pop("value"), 50.0, places=4)
        self.assertEqual(result, {"sid": "7ec.622002.24", "name": "SOC", "text": "50.00", "unit": "%"})

    def test_list_does_not_connect(self):
        with mock.patch.object(Elm327, "open", side_effect=AssertionError("connected")):
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(cli.main(["--list", "--table", "LBC"]), 0)
        self.assertIn("query 2101", out.getvalue())

    def test_ecu_dump_only_reads(self):
        dongle = kangoo()
        code, _, _ = run_cli(dongle, "--table", "all", "--kind", "diag")
        self.assertEqual(code, 0)
        session = {(0x792, "10c0"), (0x792, "3e01")}  # charger needs a session, as in CanZE
        services = {request[:2] for header, request in dongle.sent if (header, request) not in session}
        self.assertEqual(services, {"21", "22"})
        self.assertIn((0x792, "10c0"), dongle.sent)

    def test_main_table_opens_no_session(self):
        dongle = kangoo()
        run_cli(dongle, "--kind", "diag")
        self.assertEqual({request[:2] for _, request in dongle.sent}, {"21", "22"})

    def test_no_dongle(self):
        silent = FakeDongle()
        silent.write = lambda data: None
        code, _, err = run_cli(silent, "--filter", "^5da")
        self.assertEqual(code, 1)
        self.assertIn("no ELM327", err)


if __name__ == "__main__":
    unittest.main()
