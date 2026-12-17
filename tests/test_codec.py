#!/usr/bin/env python3
# Copyright (C) 2026 NAVRobotec Pvt Ltd
# Author: Ragnar Vallhala
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""NavLink v2 Python codec tests + spec §16 conformance vectors.

Run directly (`python3 tests/test_codec.py`) or via `tests/run_tests.py`, which
also compiles the C codec and checks cross-language parity.
"""
import os
import struct
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)                                  # generate.py
sys.path.insert(0, os.path.join(ROOT, "generated", "python"))  # navlink_msgs.py

import generate  # noqa: E402

# Ensure the generated module exists before importing it.
if not os.path.exists(os.path.join(ROOT, "generated", "python", "navlink_msgs.py")):
    os.system(f"{sys.executable} {os.path.join(ROOT, 'generate.py')} >/dev/null")

import navlink_msgs as nl  # noqa: E402

with open(os.path.join(ROOT, "dialect.json")) as fh:
    import json
    DIALECT = json.load(fh)


# ── test-side frame layer (spec §3/§4) — NOT generated; exercises the generated
#    crc16 + per-message CRC_EXTRA in real framing. ─────────────────────────────
SYNC = 0x56
VERSION_V2 = 0x02


def build_frame(msgid, payload, crc_extra, *, seq=0, sysid=1, compid=1, incompat=0,
                truncate=True):
    """Assemble an unsecured v2 frame (spec §3.2, §4.2, §5.6)."""
    if truncate:
        payload = payload.rstrip(b"\x00")           # trailing-zero truncation (§5.6)
    hdr = bytes([SYNC, VERSION_V2, len(payload), incompat, seq, sysid, compid,
                 msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF])
    crc = nl.crc16(hdr[1:] + payload)               # exclude sync (§4.2)
    crc = nl.crc_accumulate(crc_extra, crc)         # CRC_EXTRA accumulated last
    return hdr + payload + struct.pack("<H", crc)


def parse_frame(frame):
    """Validate + split a v2 frame. Returns (msgid, payload_padded_len_hint, payload)."""
    assert frame[0] == SYNC and frame[1] == VERSION_V2
    plen = frame[2]
    payload = frame[10:10 + plen]
    msgid = frame[7] | (frame[8] << 8) | (frame[9] << 16)
    rx_crc = struct.unpack_from("<H", frame, 10 + plen)[0]
    return msgid, payload, rx_crc


def verify_frame(frame, crc_extra):
    msgid, payload, rx_crc = parse_frame(frame)
    crc = nl.crc16(frame[1:10] + payload)
    crc = nl.crc_accumulate(crc_extra, crc)
    return crc == rx_crc, msgid, payload


def demux_version(byte0, byte1):
    """Spec §3.4 / §16.5."""
    if byte0 != SYNC:
        return "resync"
    if (byte1 & 0x0F) == 0x01:
        return "v1"
    if byte1 == 0x02:
        return "v2"
    return "resync"


# ── tests ─────────────────────────────────────────────────────────────────────
class TestCRC(unittest.TestCase):
    def test_crc16_self_check(self):                     # §16.1
        self.assertEqual(nl.crc16(b"123456789"), 0x6F91)

    def test_crc_extra_is_excluded_zero_is_valid(self):
        # a checksum of 0x0000 must not be special-cased (§4.2); just sanity that
        # crc16 of empty is the init value.
        self.assertEqual(nl.crc16(b""), 0xFFFF)


class TestCrcExtraContract(unittest.TestCase):
    def test_attitude_euler_golden(self):                # §16.2 worked example
        # Pinned golden value; both C and Python must agree (cross-checked in
        # run_tests.py). If this changes, the wire layout changed.
        self.assertEqual(nl.AttitudeEuler.CRC_EXTRA, 213)

    def test_crc_extra_matches_manual_string(self):
        # Recompute the §4.3 input string for ATTITUDE_EULER independently.
        s = b"ATTITUDE_EULER "
        for name in ("roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"):
            s += b"f32 " + name.encode() + b" "
        crc = 0xFFFF
        for b in s:
            crc = nl.crc_accumulate(b, crc)
        expected = ((crc & 0xFF) ^ (crc >> 8)) & 0xFF
        self.assertEqual(expected, nl.AttitudeEuler.CRC_EXTRA)

    def test_extension_excluded_from_crc_extra(self):
        # IMU_RAW has an extension field (sample_time_us). Removing it from the
        # dialect must NOT change CRC_EXTRA (spec §4.3 / §5.5).
        msg = next(m for m in DIALECT["messages"] if m["name"] == "IMU_RAW")
        self.assertTrue(any(f.get("extension") for f in msg["fields"]))
        no_ext = dict(msg, fields=[f for f in msg["fields"] if not f.get("extension")])
        self.assertEqual(generate.crc_extra(msg), generate.crc_extra(no_ext))
        self.assertEqual(generate.crc_extra(msg), nl.ImuRaw.CRC_EXTRA)


class TestRoundTrip(unittest.TestCase):
    def test_all_messages_round_trip(self):
        for cls in nl.MSGID_TO_CLASS.values():
            with self.subTest(msg=cls.__name__):
                obj = cls()
                buf = obj.pack()
                self.assertEqual(len(buf), cls.WIRE_SIZE,
                                 f"{cls.__name__} packed {len(buf)} != WIRE_SIZE {cls.WIRE_SIZE}")
                back = cls.unpack(buf)
                self.assertEqual(back.pack(), buf)

    def test_attitude_euler_values(self):
        a = nl.AttitudeEuler(roll=0.5, pitch=-0.25, yaw=1.0,
                             rollspeed=0.1, pitchspeed=0.2, yawspeed=0.3)
        b = nl.AttitudeEuler.unpack(a.pack())
        self.assertAlmostEqual(b.roll, 0.5, places=6)
        self.assertAlmostEqual(b.yawspeed, 0.3, places=6)

    def test_u24_command_ack(self):
        k = nl.CommandAck(command=0x123456, req_seq=7,
                          result=nl.CommandResult.ACCEPTED, progress=100, result_param2=-3)
        k2 = nl.CommandAck.unpack(k.pack())
        self.assertEqual(k2.command, 0x123456)
        self.assertEqual(k2.result_param2, -3)

    def test_char_array(self):
        pv = nl.ParamValue(param_id="ROLL_KP", index=2, count=40, generation=5,
                           type=nl.ParamType.F32, value=list(range(8)))
        pv2 = nl.ParamValue.unpack(pv.pack())
        self.assertEqual(pv2.param_id, "ROLL_KP")
        self.assertEqual(pv2.value, list(range(8)))


def build_canonical(cls, msg):
    """Instance filled with the shared deterministic per-field values."""
    obj = cls()
    for (name, _, _), v in zip(cls._FIELDS, generate.canonical_values(msg)):
        setattr(obj, name, v)
    return obj


BY_ID = {m["msgid"]: m for m in DIALECT["messages"]}


class TestValueRoundTrip(unittest.TestCase):
    """Round-trip every message with non-trivial values across every field type."""

    def _assert_eq(self, cls, a, b):
        for name, ftype, ln in cls._FIELDS:
            va, vb = getattr(a, name), getattr(b, name)
            if ftype in ("f32", "f64"):
                if ln is None:
                    self.assertAlmostEqual(va, vb, places=4, msg=f"{cls.__name__}.{name}")
                else:
                    for x, y in zip(va, vb):
                        self.assertAlmostEqual(x, y, places=4, msg=f"{cls.__name__}.{name}")
            else:
                self.assertEqual(va, vb, f"{cls.__name__}.{name}")

    def test_all_messages_value_round_trip(self):
        for msgid, cls in nl.MSGID_TO_CLASS.items():
            with self.subTest(msg=cls.__name__):
                obj = build_canonical(cls, BY_ID[msgid])
                self._assert_eq(cls, obj, cls.unpack(obj.pack()))


class TestTypeExtremes(unittest.TestCase):
    def test_u64_extremes(self):
        t = nl.TimeSync(role=1, seq=9, t1_gcs_tx=0xFFFFFFFFFFFFFFFF,
                        t3_fc_tx=0x0102030405060708, commanded_offset_ms=-2147483648)
        u = nl.TimeSync.unpack(t.pack())
        self.assertEqual(u.t1_gcs_tx, 0xFFFFFFFFFFFFFFFF)
        self.assertEqual(u.t3_fc_tx, 0x0102030405060708)
        self.assertEqual(u.commanded_offset_ms, -2147483648)

    def test_signed_negative_array(self):
        g = nl.CmdSetMotorGeometry(spin=[1, -1, 1, -1])
        self.assertEqual(nl.CmdSetMotorGeometry.unpack(g.pack()).spin, [1, -1, 1, -1])

    def test_i32_negative(self):
        k = nl.CommandAck(result_param2=-2000000000)
        self.assertEqual(nl.CommandAck.unpack(k.pack()).result_param2, -2000000000)

    def test_u24_max(self):
        k = nl.CommandAck(command=0xFFFFFF)
        self.assertEqual(nl.CommandAck.unpack(k.pack()).command, 0xFFFFFF)

    def test_float_array(self):
        c = nl.CalibrationStatus(step=8, progress=50, coverage=[1.25, -2.5, 3.75])
        c2 = nl.CalibrationStatus.unpack(c.pack())
        self.assertEqual(c2.coverage, [1.25, -2.5, 3.75])


class TestEdgeUnpack(unittest.TestCase):
    def test_oversize_buffer_clamped(self):
        extra = nl.AttitudeEuler(roll=1.0).pack() + b"\xAA" * 8
        self.assertAlmostEqual(nl.AttitudeEuler.unpack(extra).roll, 1.0, places=6)

    def test_short_buffer_zero_filled(self):
        pv = nl.ParamValue.unpack(b"\x01\x02")
        self.assertEqual(pv.count, 0)
        self.assertEqual(pv.value, [0] * 8)

    def test_empty_buffer(self):
        self.assertEqual(nl.PerfFifo.unpack(b"").drops, 0)


class TestRegistry(unittest.TestCase):
    def test_crc_extra_dict_matches_classes(self):
        for msgid, cls in nl.MSGID_TO_CLASS.items():
            self.assertEqual(nl.CRC_EXTRA[msgid], cls.CRC_EXTRA)

    def test_registry_covers_dialect(self):
        # The checked-in registry is the PROD profile, and generate.py drops
        # test-flagged messages from it (--profile prod, generate.py:1083).
        # Comparing against the unfiltered dialect asks the prod codec to carry
        # HW_TEST_*, which is exactly what the profile split exists to prevent
        # -- and what test_msgids_in_core_half below asserts it does not.
        prod = {m["msgid"] for m in DIALECT["messages"] if not m.get("test")}
        self.assertEqual(prod, set(nl.MSGID_TO_CLASS))

    def test_msgids_in_core_half(self):
        for msgid in nl.MSGID_TO_CLASS:
            self.assertLessEqual(msgid, 0x7FFFFF)


class TestXferSubstrate(unittest.TestCase):
    """Lock the bulk-transfer (FTP) wire — docs/plans/navlink-xfer-substrate.md.
    XFER_DATA is sized to ride 1 byte under the 255 payload cap; if a field is
    ever added these guard the regression at the codec layer (the C generator's
    <=255 validator is the other backstop)."""

    def test_xfer_data_wire_is_254(self):                 # 1 B under the 255 cap
        self.assertEqual(nl.XferData.WIRE_SIZE, 254)
        # header (session,flags,len,offset) = 7 B → 247 B data chunk
        self.assertEqual(nl.XferData.WIRE_SIZE - 7, 247)

    def test_every_xfer_msg_under_payload_cap(self):
        for cls in (nl.XferOpen, nl.XferInfo, nl.XferData, nl.XferAck, nl.XferClose):
            self.assertLessEqual(cls.WIRE_SIZE, 255, cls.__name__)

    def test_xfer_data_trusts_len_not_array_tail(self):
        # final short chunk: len=3 of a 247 array; trailing zeros truncate on wire
        d = nl.XferData(session=1, flags=int(nl.XferFlags.EOF), len=3,
                        offset=512, data=[0xAA, 0xBB, 0xCC] + [0] * 244)
        buf = d.pack()
        self.assertEqual(len(buf), nl.XferData.WIRE_SIZE)
        rt = nl.XferData.unpack(buf)
        self.assertEqual(rt.len, 3)
        self.assertEqual(list(rt.data[:3]), [0xAA, 0xBB, 0xCC])

    def test_xfer_open_is_a_command(self):                # auto-ack + time-sync gate
        self.assertTrue(8192 <= nl.XferOpen.MSGID <= 0x2FFF)
        self.assertTrue(8192 <= nl.XferClose.MSGID <= 0x2FFF)


class TestFraming(unittest.TestCase):
    def test_heartbeat_frame_layout(self):               # §16.3 step 1
        hb = nl.Heartbeat(type=2, autopilot=1, base_mode=0, system_status=4,
                          nav_state=int(nl.NavState.STANDBY), capabilities=0xABCD,
                          timestamp=0x00010203)
        frame = build_frame(nl.Heartbeat.MSGID, hb.pack(), nl.Heartbeat.CRC_EXTRA,
                            seq=0, sysid=1, compid=1, truncate=False)
        self.assertEqual(frame[0], 0x56)
        self.assertEqual(frame[1], 0x02)
        self.assertEqual(frame[3], 0x00)                 # incompat
        self.assertEqual(frame[4], 0x00)                 # seq
        self.assertEqual(frame[5], 0x01)                 # sysid
        self.assertEqual(frame[6], 0x01)                 # compid
        self.assertEqual(frame[7:10], b"\x00\x00\x00")   # msgid 0
        ok, msgid, payload = verify_frame(frame, nl.Heartbeat.CRC_EXTRA)
        self.assertTrue(ok)
        self.assertEqual(msgid, 0)
        self.assertEqual(nl.Heartbeat.unpack(payload).capabilities, 0xABCD)

    def test_truncation_round_trip(self):                # §16.3 step 3 / §5.6
        hb = nl.Heartbeat(type=1)                        # everything else 0 → trailing zeros
        full = hb.pack()
        frame = build_frame(nl.Heartbeat.MSGID, full, nl.Heartbeat.CRC_EXTRA)
        self.assertLess(frame[2], len(full))             # payload was shortened
        ok, msgid, payload = verify_frame(frame, nl.Heartbeat.CRC_EXTRA)
        self.assertTrue(ok)
        hb2 = nl.Heartbeat.unpack(payload)               # unpack zero-fills (§5.6)
        self.assertEqual(hb2.type, 1)
        self.assertEqual(hb2.timestamp, 0)

    def test_crc_detects_corruption(self):
        frame = bytearray(build_frame(nl.AttitudeEuler.MSGID,
                                      nl.AttitudeEuler(roll=1.0).pack(),
                                      nl.AttitudeEuler.CRC_EXTRA))
        frame[11] ^= 0xFF                                # flip a payload byte
        ok, _, _ = verify_frame(bytes(frame), nl.AttitudeEuler.CRC_EXTRA)
        self.assertFalse(ok)

    def test_version_demux(self):                        # §16.5
        self.assertEqual(demux_version(0x56, 0x31), "v1")
        self.assertEqual(demux_version(0x56, 0x02), "v2")
        self.assertEqual(demux_version(0x56, 0x07), "resync")
        self.assertEqual(demux_version(0x55, 0x02), "resync")

    def test_all_messages_frame_round_trip(self):
        """Every message survives frame assembly → CRC verify → unpack (with §5.6
        truncation), across every field type."""
        for msgid, cls in nl.MSGID_TO_CLASS.items():
            with self.subTest(msg=cls.__name__):
                payload = build_canonical(cls, BY_ID[msgid]).pack()
                frame = build_frame(msgid, payload, cls.CRC_EXTRA, seq=msgid & 0xFF)
                ok, mid, rx = verify_frame(frame, cls.CRC_EXTRA)
                self.assertTrue(ok)
                self.assertEqual(mid, msgid)
                # unpack zero-fills the truncated tail back to the full payload
                self.assertEqual(cls.unpack(rx).pack(), cls.unpack(payload).pack())

    def test_unknown_msgid_crc_mismatch(self):
        # A frame whose CRC_EXTRA the receiver doesn't know fails the check.
        frame = build_frame(nl.Heartbeat.MSGID, nl.Heartbeat(type=3).pack(),
                            nl.Heartbeat.CRC_EXTRA)
        ok, _, _ = verify_frame(frame, crc_extra=(nl.Heartbeat.CRC_EXTRA ^ 0x01))
        self.assertFalse(ok)


class TestFrameCodec(unittest.TestCase):
    """The generated encoder + incremental Parser (frame layer)."""

    def test_encode_parse_all_messages(self):
        for msgid, cls in nl.MSGID_TO_CLASS.items():
            with self.subTest(msg=cls.__name__):
                obj = build_canonical(cls, BY_ID[msgid])
                got = []
                h = nl.Handlers(**{nl.MSGID_TO_HANDLER[msgid]: lambda f, m: got.append((f, m))})
                p = nl.Parser(h)
                p.push(nl.encode(obj, seq=msgid & 0xFF, sysid=1, compid=2))
                self.assertEqual(len(got), 1)
                frame, msg = got[0]
                self.assertEqual(frame.msgid, msgid)
                self.assertEqual(frame.seq, msgid & 0xFF)
                self.assertEqual(frame.compid, 2)
                self.assertEqual(msg.pack(), obj.pack())   # decoded == original

    def test_parser_handles_split_and_back_to_back(self):
        a = nl.encode(nl.AttitudeEuler(roll=0.5), seq=1)
        b = nl.encode(nl.Heartbeat(type=2), seq=2)
        stream = a + b
        got = []
        h = nl.Handlers(on_attitude_euler=lambda f, m: got.append("att"),
                        on_heartbeat=lambda f, m: got.append("hb"))
        p = nl.Parser(h)
        for i in range(0, len(stream), 3):                 # feed in 3-byte chunks
            p.push(stream[i:i + 3])
        self.assertEqual(got, ["att", "hb"])

    def test_parser_crc_error_and_resync(self):
        bad = bytearray(nl.encode(nl.AttitudeEuler(roll=1.0)))
        bad[11] ^= 0xFF
        good = nl.encode(nl.Heartbeat(type=1))
        errs, hbs = [], []
        h = nl.Handlers(on_crc_error=lambda f: errs.append(f.msgid),
                        on_heartbeat=lambda f, m: hbs.append(m.type))
        p = nl.Parser(h)
        p.push(bytes(bad) + good)                          # bad frame, then a valid one
        self.assertEqual(errs, [1026])
        self.assertEqual(hbs, [1])                          # resynced and decoded the next frame

    def test_parser_stray_sync_before_frame(self):          # §3.4: demux on byte 1
        hbs = []
        p = nl.Parser(nl.Handlers(on_heartbeat=lambda f, m: hbs.append(m.type)))
        p.push(b"\x56" + nl.encode(nl.Heartbeat(type=1)))   # 0x56 then a real frame
        p.push(b"\x56\x11" + nl.encode(nl.Heartbeat(type=2)))  # v1-looking byte 1
        self.assertEqual(hbs, [1, 2])

    def test_parser_drops_unknown_incompat_flags(self):      # §3.3
        hb = nl.Heartbeat(type=1)
        hbs = []
        p = nl.Parser(nl.Handlers(on_heartbeat=lambda f, m: hbs.append(m.type),
                                  on_crc_error=lambda f: hbs.append("crc")))
        p.push(build_frame(hb.MSGID, hb.pack(), hb.CRC_EXTRA, incompat=0x10))  # CRC-valid
        p.push(nl.encode(hb))                              # framing is not lost
        self.assertEqual(hbs, [1])

    def test_unknown_msgid(self):
        frame = nl.encode(nl.Heartbeat(type=1))
        frame = bytearray(frame)
        frame[7] = 0x99                                     # mangle msgid to an unknown one
        # recompute CRC so it's a *valid* frame with an unknown id (exercises on_unknown)
        unknown = []
        p = nl.Parser(nl.Handlers(on_unknown=lambda f: unknown.append(f.msgid)))
        # rebuild with a real unknown msgid via raw framing
        raw = bytes([0x56, 0x02, 0, 0, 0, 1, 1, 0x77, 0x77, 0x77])
        crc = nl.crc16(raw[1:])                             # no CRC_EXTRA known; parser only needs to skip
        p.push(raw + bytes([crc & 0xFF, crc >> 8]))
        self.assertEqual(unknown, [0x777777])


class TestParserRobustness(unittest.TestCase):
    """#136: resync after a rejected frame, unknown msgids, command auto-ack."""

    HB = nl.Heartbeat(type=3)

    def _hb_parser(self):
        seen = []
        h = nl.Handlers(on_heartbeat=lambda f, m: seen.append(m.type),
                        on_crc_error=lambda f: seen.append("crc"),
                        on_unknown=lambda f: seen.append(("unk", f.msgid)))
        return nl.Parser(h), seen

    def test_false_sync_unknown_id_does_not_swallow_frame(self):
        # 56 02 C8 00 claims a 200 B payload; the real frame starts inside its span.
        p, seen = self._hb_parser()
        p.push(b"\x56\x02\xC8\x00" + nl.encode(self.HB) + b"\x00" * 260)
        self.assertEqual([s for s in seen if s == 3], [3])

    def test_false_sync_crc_failure_does_not_swallow_frame(self):
        # A false header with a KNOWN msgid (HEARTBEAT, 0) so the CRC check fails, with a
        # real frame inside the 32 B payload span it claims.
        p, seen = self._hb_parser()
        false_hdr = bytes([0x56, 0x02, 0x20, 0x00, 0, 1, 1, 0, 0, 0])
        p.push(false_hdr + nl.encode(self.HB) + b"\x00" * 60)
        self.assertEqual(seen[0], "crc")
        self.assertEqual([s for s in seen if s == 3], [3])

    def test_false_syncs_nested(self):
        # Two stacked false headers, then a frame, then a second frame: both recovered.
        p, seen = self._hb_parser()
        junk = bytes([0x56, 0x02, 0x20, 0x00, 0, 1, 1, 0, 0, 0])
        p.push(junk + junk + nl.encode(self.HB) + nl.encode(nl.Heartbeat(type=4)) + b"\x00" * 80)
        self.assertEqual([s for s in seen if isinstance(s, int)], [3, 4])

    def test_incompat_reject_rescans(self):
        # 56 02 00 10 ... is rejected by §3.3; a real frame hidden in its header is recovered.
        p, seen = self._hb_parser()
        p.push(bytes([0x56, 0x02, 0x00, 0x10]) + nl.encode(self.HB))
        self.assertEqual(seen, [3])

    def test_unknown_msgid_is_unverified_notification_only(self):
        # §4.3: no CRC_EXTRA => unverifiable, undecodable. Notified once, nothing dispatched.
        unknown, dispatched = [], []
        p = nl.Parser(nl.Handlers(on_unknown=lambda f: unknown.append(f.msgid),
                                  on_default=lambda f, m: dispatched.append(m)))
        raw = bytes([0x56, 0x02, 0, 0, 0, 1, 1, 0x77, 0x77, 0x77])
        crc = nl.crc16(raw[1:])
        p.push(raw + bytes([crc & 0xFF, crc >> 8]))
        self.assertEqual(unknown, [0x777777])
        self.assertEqual(dispatched, [])
        # a bad-CRC unknown frame is reported too: nothing could have said otherwise
        p.push(raw + b"\x00\x00")
        self.assertEqual(len(unknown), 2)

    def test_unknown_frame_does_not_block_following_frame(self):
        p, seen = self._hb_parser()
        raw = bytes([0x56, 0x02, 0, 0, 0, 1, 1, 0x77, 0x77, 0x77, 0, 0])
        p.push(raw + nl.encode(self.HB))
        self.assertEqual([s for s in seen if s == 3], [3])

    # -- auto-ack (parity with the C dispatch) --
    def _cmd_parser(self, **kw):
        out = []
        h = nl.Handlers(send=out.append, sysid=7, compid=9, **kw)
        return nl.Parser(h), out

    def _decode_ack(self, frame):
        got = []
        nl.Parser(nl.Handlers(on_command_ack=lambda f, m: got.append((f, m)))).push(frame)
        self.assertEqual(len(got), 1)
        return got[0]

    def test_command_autoack_accepted_by_default(self):
        p, out = self._cmd_parser(on_cmd_arm=lambda f, m: None)
        p.push(nl.encode(nl.CmdArm(req_seq=42, force=1)))
        self.assertEqual(len(out), 1)
        f, m = self._decode_ack(out[0])
        self.assertEqual((m.command, m.req_seq, m.result), (nl.CmdArm.MSGID, 42, nl.CommandResult.ACCEPTED))
        self.assertEqual((f.sysid, f.compid), (7, 9))
        self.assertEqual(f.seq, 42)       # legacy fallback (no next_seq wired): C reuses req_seq too

    def test_command_autoack_uses_next_seq(self):
        # #131 / spec 3.5: the ACK's frame seq is the sender's own counter, shared
        # with its other frames, never the request's req_seq. Mirrors test_c.c.
        tx = [253]
        def next_seq():
            v = tx[0]; tx[0] = (tx[0] + 1) % 256; return v
        out = []
        p = nl.Parser(nl.Handlers(on_cmd_arm=lambda f, m: None, send=out.append,
                                  sysid=7, compid=9, next_seq=next_seq))
        p.push(nl.encode(nl.CmdArm(req_seq=42)))
        f, m = self._decode_ack(out[0])
        self.assertEqual((f.seq, m.req_seq), (253, 42))     # not 42
        self.assertEqual(next_seq(), 254)                    # app telemetry shares the counter
        p.push(nl.encode(nl.CmdArm(req_seq=42)))             # same req_seq, seq still advances
        self.assertEqual(self._decode_ack(out[1])[0].seq, 255)
        p.push(nl.encode(nl.CmdArm(req_seq=1)))
        self.assertEqual(self._decode_ack(out[2])[0].seq, 0)  # wrap
        h = nl.Handlers(send=out.append, sysid=7, compid=9, next_seq=next_seq)
        nl.command_ack_send(h, nl.CmdArm.MSGID, 99, nl.Ack(nl.CommandResult.ACCEPTED, 0, 0))
        self.assertEqual(self._decode_ack(out[3])[0].seq, 1)  # deferred path

    def test_command_autoack_handler_result(self):
        p, out = self._cmd_parser(on_cmd_arm=lambda f, m: nl.Ack(nl.CommandResult.DENIED, 0, -5))
        p.push(nl.encode(nl.CmdArm(req_seq=1)))
        _, m = self._decode_ack(out[0])
        self.assertEqual((m.result, m.result_param2), (nl.CommandResult.DENIED, -5))

    def test_command_without_handler_is_unsupported(self):
        seen = []
        p, out = self._cmd_parser(on_default=lambda f, m: seen.append(m))
        p.push(nl.encode(nl.CmdArm(req_seq=3)))
        _, m = self._decode_ack(out[0])
        self.assertEqual(m.result, nl.CommandResult.UNSUPPORTED)
        self.assertEqual(len(seen), 1)

    def test_command_gate_blocks_handler(self):
        ran = []
        p, out = self._cmd_parser(
            on_cmd_arm=lambda f, m: ran.append(1),
            command_gate=lambda cmd: nl.CommandResult.TEMPORARILY_REJECTED)
        p.push(nl.encode(nl.CmdArm(req_seq=4)))
        self.assertEqual(ran, [])
        _, m = self._decode_ack(out[0])
        self.assertEqual(m.result, nl.CommandResult.TEMPORARILY_REJECTED)

    def test_command_gate_deferred_runs_handler(self):    # C: deferred gate has result ACCEPTED
        ran = []
        p, out = self._cmd_parser(
            on_cmd_arm=lambda f, m: ran.append(1) or nl.CommandResult.DENIED,
            command_gate=lambda cmd: nl.ACK_DEFERRED)
        p.push(nl.encode(nl.CmdArm(req_seq=4)))
        self.assertEqual(ran, [1])
        _, m = self._decode_ack(out[0])
        self.assertEqual(m.result, nl.CommandResult.DENIED)

    def test_command_deferred_sends_no_ack(self):
        p, out = self._cmd_parser(on_cmd_arm=lambda f, m: nl.ACK_DEFERRED)
        p.push(nl.encode(nl.CmdArm(req_seq=5)))
        self.assertEqual(out, [])

    def test_no_send_means_no_ack_and_non_command_never_acked(self):
        p = nl.Parser(nl.Handlers(on_cmd_arm=lambda f, m: None))   # send unset: legacy behaviour
        p.push(nl.encode(nl.CmdArm(req_seq=6)))
        p, out = self._cmd_parser(on_heartbeat=lambda f, m: None)
        p.push(nl.encode(self.HB))
        self.assertEqual(out, [])

    def test_bad_crc_command_is_not_acked(self):
        p, out = self._cmd_parser(on_cmd_arm=lambda f, m: None)
        fr = bytearray(nl.encode(nl.CmdArm(req_seq=8, force=1)))
        fr[-1] ^= 0xFF
        p.push(bytes(fr))
        self.assertEqual(out, [])


class TestDialectValidation(unittest.TestCase):
    def test_clean_dialect_passes(self):
        self.assertEqual(generate.validate(DIALECT), [])

    def test_messages_are_in_msgid_order(self):
        # navlink_handlers_t has one on_<msg> slot per message, in dialect order, so
        # a message inserted out of order silently moves every later slot (a C ABI
        # change). Keep dialect.json sorted by msgid. This test only enforces the order: a
        # new message must also take a msgid ABOVE the current maximum, or it still
        # shifts the slots after it (ABI.md section 10).
        ids = [m["msgid"] for m in DIALECT["messages"]]
        self.assertEqual(ids, sorted(ids), "dialect.json messages must be in msgid order")

    def test_dialect_matches_schema(self):                  # §7.4
        try:
            import jsonschema
        except ImportError:
            self.skipTest("jsonschema not installed (CI installs it)")
        with open(os.path.join(ROOT, "dialect.schema.json")) as fh:
            jsonschema.validate(DIALECT, json.load(fh))

    def test_extension_index_gap_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "A",
             "fields": [{"index": 0, "name": "x", "type": "u8"},
                        {"index": 2, "name": "y", "type": "u8", "extension": True}]},
        ]}
        self.assertTrue(any("extension indices" in e for e in generate.validate(bad)))

    def test_undeclared_section_rejected(self):
        bad = {"sections": {"a": {"title": "A", "sections": {"b": {"title": "B"}}}},
               "messages": [
            {"msgid": 1, "name": "A", "section": "a.b",
             "fields": [{"index": 0, "name": "x", "type": "u8"}]},
            {"msgid": 2, "name": "B", "section": "a.c",
             "fields": [{"index": 0, "name": "x", "type": "u8"}]},
        ]}
        errs = [e for e in generate.validate(bad) if "section" in e]
        self.assertEqual(errs, ["message B: section 'a.c' is not declared in sections"])

    def test_duplicate_msgid_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "A", "fields": [{"index": 0, "name": "x", "type": "u8"}]},
            {"msgid": 1, "name": "B", "fields": [{"index": 0, "name": "x", "type": "u8"}]},
        ]}
        self.assertTrue(any("duplicate msgid" in e for e in generate.validate(bad)))

    def test_noncontiguous_indices_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "A",
             "fields": [{"index": 0, "name": "x", "type": "u8"},
                        {"index": 2, "name": "y", "type": "u8"}]},
        ]}
        self.assertTrue(any("contiguous" in e for e in generate.validate(bad)))

    def test_vendor_msgid_rejected(self):
        bad = {"messages": [
            {"msgid": 0x800000, "name": "V",
             "fields": [{"index": 0, "name": "x", "type": "u8"}]},
        ]}
        self.assertTrue(any("core half" in e for e in generate.validate(bad)))

    def test_oversize_payload_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "BIG",
             "fields": [{"index": 0, "name": "x", "type": "u8", "len": 256}]},
        ]}
        self.assertTrue(any("> 255" in e for e in generate.validate(bad)))

    def test_battery_flags_is_a_disjoint_bitmask(self):
        """BATTERY.flags must be able to carry several reasons at once.

        The point of replacing the old boolean `valid` is that a reading can be
        unbelievable for more than one reason and a consumer has to tell them
        apart. If the bits were not disjoint powers of two, OR-ing them would
        lose information silently -- worse than the boolean it replaced, because
        it would look like it worked.
        """
        entries = {e["name"]: e["value"]
                   for e in DIALECT["enums"]["battery_flags"]["entries"]}
        self.assertEqual(entries["NONE"], 0, "NONE must be the empty mask")
        bits = [v for n, v in entries.items() if n != "NONE"]
        for v in bits:
            self.assertEqual(v & (v - 1), 0, f"{v} is not a single bit")
        self.assertEqual(len(set(bits)), len(bits), "two flags share a bit")

    def test_battery_flags_round_trips_several_bits(self):
        """A pack present and measured, with a railed converter on top: three
        bits through the real encoder and the incremental Parser."""
        e = {x["name"]: x["value"]
             for x in DIALECT["enums"]["battery_flags"]["entries"]}
        mask = e["PRESENT"] | e["CONVERTED"] | e["RAILED"]
        got = []
        h = nl.Handlers(**{nl.MSGID_TO_HANDLER[nl.Battery.MSGID]:
                           lambda f, m: got.append(m)})
        p = nl.Parser(h)
        p.push(nl.encode(nl.Battery(voltage=12.46, counts=1091, flags=mask), seq=7))
        self.assertEqual(len(got), 1)
        self.assertEqual(got[0].flags, mask)
        self.assertEqual(got[0].counts, 1091)
        self.assertAlmostEqual(got[0].voltage, 12.46, places=3)

    def test_battery_flags_is_bound_to_its_enum(self):
        """An unbound u8 generates no names, so nothing could decode a reason --
        the field would be a magic number again."""
        batt = next(m for m in DIALECT["messages"] if m["name"] == "BATTERY")
        f = next(f for f in batt["fields"] if f["name"] == "flags")
        self.assertEqual(f.get("enum"), "battery_flags")
        self.assertFalse(any(x["name"] == "valid" for x in batt["fields"]),
                         "the boolean `valid` must be gone, not shadowed")

    def test_unknown_type_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "A", "fields": [{"index": 0, "name": "x", "type": "f128"}]},
        ]}
        self.assertTrue(any("unknown type" in e for e in generate.validate(bad)))

    def test_unknown_enum_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "A",
             "fields": [{"index": 0, "name": "x", "type": "u8", "enum": "nope"}]},
        ]}
        self.assertTrue(any("unknown enum" in e for e in generate.validate(bad)))

    def test_duplicate_field_name_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "A",
             "fields": [{"index": 0, "name": "x", "type": "u8"},
                        {"index": 1, "name": "x", "type": "u8"}]},
        ]}
        self.assertTrue(any("duplicate field name" in e for e in generate.validate(bad)))

    def test_duplicate_message_name_rejected(self):
        bad = {"messages": [
            {"msgid": 1, "name": "A", "fields": [{"index": 0, "name": "x", "type": "u8"}]},
            {"msgid": 2, "name": "A", "fields": [{"index": 0, "name": "x", "type": "u8"}]},
        ]}
        self.assertTrue(any("duplicate message name" in e for e in generate.validate(bad)))


class TestFaultStatus(unittest.TestCase):
    """FAULT_STATUS (msgid 11) and the shared fault table (faults.json)."""

    with open(os.path.join(ROOT, "faults.json")) as _fh:
        FAULTS = json.load(_fh)["faults"]

    def test_wire_order_is_id_severity_active_text(self):
        m = nl.FaultStatus(id=0x0110, severity=nl.Severity.WARNING,
                           active=nl.FaultActive.RAISED, text="SD mount failed")
        b = m.pack()
        self.assertEqual(len(b), 54)
        self.assertEqual(b[0:2], b"\x10\x01")             # id u16 LE first (0x0110)
        self.assertEqual(b[2], 4)                          # severity WARNING
        self.assertEqual(b[3], 1)                          # active RAISED
        self.assertEqual(b[4:19], b"SD mount failed")      # text, then NUL padding
        self.assertEqual(b[19:], b"\x00" * 35)

    def test_encode_parse_round_trip(self):
        got = []
        p = nl.Parser(nl.Handlers(on_fault_status=lambda f, m: got.append((f, m))))
        sent = nl.FaultStatus(id=nl.FaultId.IMU_INIT_FAILED, severity=nl.Severity.CRITICAL,
                              active=nl.FaultActive.CLEARED, text="IMU init failed")
        p.push(nl.encode(sent, seq=9, sysid=1, compid=1))
        self.assertEqual(len(got), 1)
        hdr, m = got[0]
        self.assertEqual(hdr.msgid, 11)
        self.assertEqual((m.id, m.severity, m.active, m.text),
                         (256, 2, 0, "IMU init failed"))

    def test_msgid_and_enum(self):
        self.assertEqual(nl.FaultStatus.MSGID, 11)
        self.assertEqual(nl.FaultActive.CLEARED, 0)
        self.assertEqual(nl.FaultActive.RAISED, 1)

    def test_fault_table_validates_against_generator(self):
        self.assertEqual(generate.validate_faults({"faults": self.FAULTS}, DIALECT), [])

    def test_every_fault_text_fits_the_wire_field(self):
        for f in self.FAULTS:
            with self.subTest(fault=f["name"]):
                self.assertLessEqual(len(f["text"].encode("utf-8")), 49)
                # ...and survives a real pack/unpack unchanged
                m = nl.FaultStatus(id=f["id"], text=f["text"])
                self.assertEqual(nl.FaultStatus.unpack(m.pack()).text, f["text"])

    def test_fault_ids_and_names_unique(self):
        ids = [f["id"] for f in self.FAULTS]
        names = [f["name"] for f in self.FAULTS]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(len(names), len(set(names)))

    def test_generated_python_table_matches_file(self):
        self.assertEqual(set(nl.FAULTS), {f["id"] for f in self.FAULTS})
        for f in self.FAULTS:
            name, sev, text = nl.FAULTS[f["id"]]
            self.assertEqual((name, text), (f["name"], f["text"]))
            self.assertEqual(sev, nl.Severity[f["severity"]])
            self.assertEqual(nl.FaultId[f["name"]], f["id"])

    def test_validator_rejects_bad_tables(self):
        ok = dict(id=0x0100, name="A", severity="ERROR", text="x")
        def errs(*fs):
            return generate.validate_faults({"faults": list(fs)}, DIALECT)
        self.assertEqual(errs(ok), [])
        self.assertTrue(any("max 49" in e for e in errs(dict(ok, text="x" * 50))))
        self.assertTrue(any("duplicate fault id" in e
                            for e in errs(ok, dict(ok, name="B"))))
        self.assertTrue(any("duplicate fault name" in e
                            for e in errs(ok, dict(ok, id=0x0101))))
        self.assertTrue(any("outside the assignable" in e for e in errs(dict(ok, id=5))))
        self.assertTrue(any("severity" in e for e in errs(dict(ok, severity="LOUD"))))
        # The C table writes the text as a plain string, so it must be ASCII.
        self.assertTrue(any("ASCII" in e for e in errs(dict(ok, text="Baro \u00e9chec"))))
        self.assertTrue(any("ASCII" in e for e in errs(dict(ok, text="bad\ttext"))))


class TestFailsafeStatus(unittest.TestCase):
    """FAILSAFE_STATUS (msgid 1051): what the FC's safety logic decided."""

    @staticmethod
    def _enum(name):
        return {e["name"]: e["value"] for e in DIALECT["enums"][name]["entries"]}

    def test_wire_order_and_size(self):
        m = nl.FailsafeStatus(batt_level=nl.BattLevel.LAND,
                              land_cause=nl.LandingCause.BATT | nl.LandingCause.RC_LOSS,
                              flags=nl.FailsafeFlags.LANDING, arm_refusal=7, cells=3)
        b = m.pack()
        self.assertEqual(nl.FailsafeStatus.MSGID, 1051)
        self.assertEqual(b, bytes([2, 5, 1, 7, 3, 0, 0, 0, 0]))   # chk_off (2), land_action (1), baro_countdown_s (1) are extensions

    def test_round_trip_through_the_parser(self):
        got = []
        p = nl.Parser(nl.Handlers(on_failsafe_status=lambda f, m: got.append((f, m))))
        sent = nl.FailsafeStatus(batt_level=3, land_cause=8, flags=1, arm_refusal=0,
                                 cells=3)
        p.push(nl.encode(sent, seq=4, sysid=1, compid=1))
        self.assertEqual(len(got), 1)
        hdr, m = got[0]
        self.assertEqual(hdr.msgid, 1051)
        self.assertEqual((m.batt_level, m.land_cause, m.flags, m.arm_refusal, m.cells),
                         (3, 8, 1, 0, 3))

    def test_bitmasks_are_disjoint_single_bits(self):
        for name in ("landing_cause", "failsafe_flags"):
            e = self._enum(name)
            self.assertEqual(e["NONE"], 0)
            bits = [v for n, v in e.items() if n != "NONE"]
            for v in bits:
                self.assertEqual(v & (v - 1), 0, f"{name}: {v} is not one bit")
            self.assertEqual(len(set(bits)), len(bits), f"{name}: shared bit")

    def test_landing_cause_bits_match_the_firmware_latch(self):
        # rc_safety.c: LAND_CAUSE_RC 1, EST 2, BATT 4, BATT_CRIT 8.
        e = self._enum("landing_cause")
        self.assertEqual((e["RC_LOSS"], e["ESTIMATOR"], e["BATT"], e["BATT_CRIT"]),
                         (1, 2, 4, 8))

    def test_failsafe_flag_values_are_fixed(self):
        # Wire values a consumer hard-codes; an appended bit never moves one.
        e = self._enum("failsafe_flags")
        self.assertEqual((e["LANDING"], e["PILOT_TOOK_OVER"], e["BATT_UNTRUSTED"],
                          e["GPS_UNTRUSTED"]), (1, 2, 4, 8))

    def test_gps_raw_is_the_nav_pvt_shape(self):
        msg = next(m for m in DIALECT["messages"] if m["name"] == "GPS_RAW")
        self.assertEqual(msg["msgid"], 1052)
        self.assertEqual(msg["section"], "flight.sensors")
        self.assertEqual([f["name"] for f in msg["fields"]],
                         ["time_us", "lat_e7", "lon_e7", "alt_mm", "vel_ned_mm_s",
                          "h_acc_mm", "v_acc_mm", "s_acc_mm_s", "pdop_x100",
                          "fix_type", "sats", "nav_flags"])
        self.assertEqual(next(f for f in msg["fields"] if f["name"] == "vel_ned_mm_s")["len"], 3)
        fix = self._enum("gps_fix_type")
        self.assertEqual([fix[k] for k in ("NO_FIX", "DEAD_RECKONING", "FIX_2D",
                                           "FIX_3D", "GNSS_DR", "TIME_ONLY")],
                         [0, 1, 2, 3, 4, 5])
        cap = self._enum("capability")
        self.assertEqual((cap["FAILSAFE_STATUS"], cap["GPS_RAW"]), (1, 2))

    def test_levels_and_refusals_are_unique_and_ordered(self):
        lv = self._enum("batt_level")
        self.assertEqual([lv[k] for k in ("OK", "WARN", "LAND", "CRITICAL")], [0, 1, 2, 3])
        ar = self._enum("arm_refusal")
        self.assertEqual(ar["NONE"], 0)
        self.assertEqual(len(set(ar.values())), len(ar))

    def test_arm_refusal_values_match_the_firmware_numbers(self):
        # The FC sends these numbers (vayu firmware/include/comm/failsafe_status.h)
        # and checks the first seven against this table; the preflight reasons
        # follow, appended at the end so no earlier value moves.
        ar = self._enum("arm_refusal")
        want = ["NONE", "SWITCH_NOT_DOWN", "THROTTLE_NOT_MIN", "NO_RC_SIGNAL",
                "ESTIMATOR_DEGRADED", "NO_INITIAL_ESTIMATE", "NO_IMU_SAMPLES",
                "BATTERY_LOW", "NOT_LEVEL", "ACC_MAGNITUDE", "NOT_STILL",
                "NO_BARO", "GYRO_OFFSET", "PREFLIGHT_STARTING", "GPS_NOT_READY"]
        self.assertEqual([ar[k] for k in want], list(range(len(want))))
        self.assertEqual(len(ar), len(want))  # nothing unnamed in between
        self.assertEqual(int(nl.ArmRefusal.PREFLIGHT_STARTING), 13)
        self.assertEqual(int(nl.ArmRefusal.GPS_NOT_READY), 14)

    def test_fields_are_bound_to_their_enums(self):
        msg = next(m for m in DIALECT["messages"] if m["name"] == "FAILSAFE_STATUS")
        bound = {f["name"]: f.get("enum") for f in msg["fields"]}
        self.assertEqual(bound["batt_level"], "batt_level")
        self.assertEqual(bound["land_cause"], "landing_cause")
        self.assertEqual(bound["flags"], "failsafe_flags")
        self.assertEqual(bound["arm_refusal"], "arm_refusal")

    def test_capability_bit_is_advertised_by_name(self):
        self.assertEqual(self._enum("capability")["FAILSAFE_STATUS"], 1)

    def test_preflight_fixed_mask_constant(self):
        self.assertEqual(self._enum("preflight_mask")["FIXED"], 0x247)
        e = self._enum("preflight_check")
        self.assertEqual(0x247, e["LINK"] | e["STATE"] | e["IMU"] | e["BATTERY"] | e["FCARM"])
        self.assertEqual(int(nl.PreflightMask.FIXED), 0x247)

    def test_chk_off_is_a_trailing_extension(self):
        base = nl.FailsafeStatus(batt_level=2, land_cause=5, flags=1, arm_refusal=7, cells=3)
        self.assertEqual(base.pack(), bytes([2, 5, 1, 7, 3, 0, 0, 0, 0]))
        # none disabled: the zero tail is truncated off the frame, so it is the 5-byte frame
        self.assertEqual(nl.encode(base, seq=1, sysid=1, compid=1)[2], 5)
        m = nl.FailsafeStatus(batt_level=2, land_cause=5, flags=1, arm_refusal=7, cells=3,
                              chk_off=0x110)
        self.assertEqual(m.pack(), bytes([2, 5, 1, 7, 3, 0x10, 0x01, 0, 0]))
        self.assertEqual(nl.encode(m, seq=1, sysid=1, compid=1)[2], 7)   # the zero land_action tail is cut
        self.assertEqual(nl.FailsafeStatus.unpack(m.pack()).chk_off, 0x110)
        # a sender that predates the field: the base bytes read as "none disabled"
        self.assertEqual(nl.FailsafeStatus.unpack(bytes([2, 5, 1, 7, 3])).chk_off, 0)
        # it does not enter CRC_EXTRA, so an old peer still accepts the frame
        msg = next(x for x in DIALECT["messages"] if x["name"] == "FAILSAFE_STATUS")
        f = next(x for x in msg["fields"] if x["name"] == "chk_off")
        self.assertTrue(f.get("extension"))
        self.assertEqual(f["index"], 5)

    def test_land_action_is_a_trailing_extension(self):
        # the action running now, after any fallback; 0 = none, which is also what a
        # sender that predates the field means
        msg = next(x for x in DIALECT["messages"] if x["name"] == "FAILSAFE_STATUS")
        f = next(x for x in msg["fields"] if x["name"] == "land_action")
        self.assertTrue(f.get("extension"))
        self.assertEqual((f["index"], f["type"], f["enum"]), (6, "u8", "failsafe_action"))
        m = nl.FailsafeStatus(batt_level=0, land_cause=1, flags=1, arm_refusal=0, cells=3,
                              chk_off=0, land_action=int(nl.FailsafeAction.RTL_LAND))
        self.assertEqual(m.pack(), bytes([0, 1, 1, 0, 3, 0, 0, 4, 0]))
        self.assertEqual(nl.encode(m, seq=1, sysid=1, compid=1)[2], 8)
        self.assertEqual(nl.FailsafeStatus.unpack(m.pack()).land_action, 4)
        # a sender that predates it (7 bytes, or the 5-byte base) reads as no action
        self.assertEqual(nl.FailsafeStatus.unpack(bytes([0, 1, 1, 0, 3, 0, 0])).land_action, 0)
        self.assertEqual(nl.FailsafeStatus.unpack(bytes([0, 1, 1, 0, 3])).land_action, 0)
        # a zero land_action is cut off the wire: the frame of a status with no action
        # and no disabled checks is still the 5-byte one
        z = nl.FailsafeStatus(batt_level=0, land_cause=0, flags=0, arm_refusal=0, cells=3)
        self.assertEqual(nl.encode(z, seq=1, sysid=1, compid=1)[2], 5)

    def test_baro_countdown_is_a_trailing_extension(self):
        # seconds left before a landing for a dead barometer under a height hold;
        # 0 = no countdown, which is also what a sender that predates it means
        msg = next(x for x in DIALECT["messages"] if x["name"] == "FAILSAFE_STATUS")
        f = next(x for x in msg["fields"] if x["name"] == "baro_countdown_s")
        self.assertTrue(f.get("extension"))
        self.assertEqual((f["index"], f["type"]), (7, "u8"))
        self.assertEqual(self._enum("landing_cause")["BARO_LOST"], 16)
        m = nl.FailsafeStatus(batt_level=0, land_cause=0, flags=0, arm_refusal=0, cells=3,
                              baro_countdown_s=7)
        self.assertEqual(m.pack(), bytes([0, 0, 0, 0, 3, 0, 0, 0, 7]))
        self.assertEqual(nl.encode(m, seq=1, sysid=1, compid=1)[2], 9)
        self.assertEqual(nl.FailsafeStatus.unpack(m.pack()).baro_countdown_s, 7)
        # a sender that predates it (8 bytes) reads as no countdown
        self.assertEqual(
            nl.FailsafeStatus.unpack(bytes([0, 1, 1, 0, 3, 0, 0, 4])).baro_countdown_s, 0)

    def test_old_peer_accepts_the_extended_frame(self):
        # CRC_EXTRA covers the core fields only. It is the value v4.4.0 shipped (246), so
        # a v4.4.0 receiver validates the 8-byte frame and ignores the tail it does not know.
        msg = next(x for x in DIALECT["messages"] if x["name"] == "FAILSAFE_STATUS")
        core = [f["name"] for f in msg["fields"] if not f.get("extension")]
        self.assertEqual(core, ["batt_level", "land_cause", "flags", "arm_refusal", "cells"])
        self.assertEqual(generate.crc_extra(msg), 246)
        self.assertEqual(nl.FailsafeStatus.CRC_EXTRA, 246)
        got = []
        p = nl.Parser(nl.Handlers(on_failsafe_status=lambda f, m: got.append(m)))
        m = nl.FailsafeStatus(batt_level=1, land_cause=1, flags=1, arm_refusal=0, cells=3,
                              chk_off=0x10, land_action=2)
        p.push(nl.encode(m, seq=5, sysid=1, compid=1))
        self.assertEqual((got[0].land_action, got[0].chk_off), (2, 0x10))

    def test_failsafe_action_values_are_fixed(self):
        e = self._enum("failsafe_action")
        self.assertEqual([e[k] for k in ("WARN", "HOLD", "LAND", "RTL", "RTL_LAND")],
                         [0, 1, 2, 3, 4])
        self.assertEqual(len(e), 5)  # nothing unnamed in between

    def test_preflight_check_bits_are_fixed_single_bits(self):
        e = self._enum("preflight_check")
        self.assertEqual([e[k] for k in ("LINK", "STATE", "IMU", "LEVEL", "STILL", "BARO",
                                         "BATTERY", "RC", "GPS", "FCARM")],
                         [1 << i for i in range(10)])
        self.assertEqual(e["NONE"], 0)

    def test_a_truncated_frame_reads_missing_fields_as_zero(self):
        # senders trim trailing zero bytes; a level-0 / cause-0 status is short
        m = nl.FailsafeStatus.unpack(bytes([0, 0, 0, 0]))
        self.assertEqual((m.batt_level, m.land_cause, m.cells), (0, 0, 0))


if __name__ == "__main__":
    unittest.main(verbosity=2)
