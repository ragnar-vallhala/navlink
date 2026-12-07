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
"""Parameter catalog (params.json): validator failures, raw words, CRC, wire fields."""
import copy
import json
import math
import os
import struct
import sys
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "generated", "python"))

import catalog  # noqa: E402

if not os.path.exists(os.path.join(ROOT, "generated", "python", "navlink_msgs.py")):
    os.system(f"{sys.executable} {os.path.join(ROOT, 'generate.py')} >/dev/null")
import navlink_msgs as nl  # noqa: E402

with open(os.path.join(ROOT, "params.json")) as fh:
    REAL = json.load(fh)
with open(os.path.join(ROOT, "dialect.json")) as fh:
    DIALECT = json.load(fh)


def entry(**kw):
    e = {"id": "T_X", "type": "F32", "min": 0.0, "max": 1.0, "default": 0.5,
         "flags": [], "group": 0, "doc": "d", "range_why": "w"}
    e.update(kw)
    return e


def cat(*entries, groups=None):
    return {"catalog": 1, "groups": groups or {}, "params": list(entries)}


def errs(*entries, groups=None):
    return catalog.validate_params(cat(*entries, groups=groups))


class TestShippedCatalog(unittest.TestCase):
    def test_valid(self):
        self.assertEqual(catalog.validate_params(REAL), [])

    def test_every_entry_justifies_its_range(self):
        for p in REAL["params"]:
            self.assertTrue(p["range_why"].strip(), p["id"])

    def test_crc_entry_is_first_and_holds_the_table_crc(self):
        r = catalog.resolved(REAL)
        self.assertEqual(r["params"][0]["id"], "SYS_PTBL_CRC")
        self.assertEqual(r["params"][0]["default"], r["table_crc"])

    def test_crc_ignores_docs_and_units(self):
        a = catalog.table_crc(REAL)
        b = copy.deepcopy(REAL)
        b["params"][1]["doc"] = "changed"
        b["params"][1]["unit"] = "x"
        b["params"][1]["range_why"] = "changed"
        self.assertEqual(catalog.table_crc(b), a)

    def test_crc_covers_the_default(self):
        # a firmware that changes a default must not keep the same CRC
        a = catalog.table_crc(REAL)
        b = copy.deepcopy(REAL)
        e = b["params"][1]
        e["default"] = e["max"]
        self.assertNotEqual(catalog.table_crc(b), a)

    def test_crc_changes_with_range_type_flags_group_and_order(self):
        base = catalog.table_crc(REAL)
        for mutate in (
            lambda c: c["params"][1].__setitem__("max", 0.5),
            lambda c: c["params"][1].__setitem__("min", 0.0001) or c["params"][1].__setitem__("default", 0.5),
            lambda c: c["params"][1].__setitem__("flags", []),
            lambda c: c["params"][1].__setitem__("group", 2),
            lambda c: c["params"].reverse(),
        ):
            c = copy.deepcopy(REAL)
            mutate(c)
            self.assertNotEqual(catalog.table_crc(c), base)

    def test_crc_matches_a_hand_computation(self):
        c = cat(entry(id="A", type="U8", min=0, max=9, default=1, flags=["PERSISTED"]))
        blob = (b"A".ljust(16, b"\0") + bytes([1, 0x08, 0]) + b"\x00\0\0\0"
                + b"\x09\0\0\0" + b"\x01\0\0\0")
        self.assertEqual(catalog.table_crc(c), zlib.crc32(blob) & 0xFFFFFFFF)

    def test_c_table_text_matches_python(self):
        h, c = catalog.gen_c(REAL)
        r = catalog.resolved(REAL)
        self.assertIn(f"NAVLINK_PARAM_COUNT {len(r['params'])}u", h)
        self.assertIn(f"0x{r['table_crc']:08X}u", h)
        self.assertEqual(c.count("{ \""), len(r["params"]))


# The table the 4.2.0 release shipped: 39 entries. The order is the wire index, so
# these ids sit at these indices for good, and their own CRC is pinned.
RELEASED_COUNT = 39
RELEASED_LAST = ("MOT_SPIN4", 38)
PREFIX_CRC_4_2_0 = 0x47375A20


def _crc_of_prefix(n):
    return catalog.table_crc({"params": REAL["params"][:n]})


class TestAppendOnly(unittest.TestCase):
    def test_released_entries_keep_their_index(self):
        ids = [p["id"] for p in REAL["params"]]
        self.assertEqual(ids[0], "SYS_PTBL_CRC")
        self.assertEqual(ids[RELEASED_LAST[1]], RELEASED_LAST[0])
        self.assertEqual(ids[RELEASED_COUNT - 1], RELEASED_LAST[0])

    def test_released_prefix_crc_is_unchanged(self):
        # computed from the 4.2.0 params.json; an edit, reorder or reinsertion in the
        # first 39 entries changes it
        self.assertEqual(_crc_of_prefix(RELEASED_COUNT), PREFIX_CRC_4_2_0)

    def test_new_entries_are_appended_in_order(self):
        ids = [p["id"] for p in REAL["params"][RELEASED_COUNT:]]
        self.assertEqual(ids[:8], ["PRE_CHK_EN", "PRE_LEVEL_WARN", "PRE_LEVEL_FAIL",
                                   "PRE_ACC_WARN", "PRE_ACC_FAIL", "PRE_STILL_DPS",
                                   "PRE_GPS_SATS", "PRE_GPS_HACC_M"])


class TestRtl(unittest.TestCase):
    P = {p["id"]: p for p in REAL["params"]}
    INDEX = {p["id"]: i for i, p in enumerate(REAL["params"])}
    # id: (type, min, max, default); the defaults are the firmware's compiled values
    SPEC = {
        "RTL_CLIMB_RATE":  ("F32", 0.1, 2.0, 0.6),
        "RTL_FAR_M":       ("F32", 5.0, 100.0, 20.0),
        "RTL_CLIMB_TMO_S": ("F32", 5.0, 120.0, 20.0),
        "RTL_WAIT_S":      ("F32", 2.0, 60.0, 10.0),
        "RTL_ALIGN_MAX_S": ("F32", 4.0, 60.0, 12.0),
        "RTL_WALL_S":      ("F32", 60.0, 3600.0, 600.0),
        "RTL_STUCK_S":     ("F32", 10.0, 120.0, 30.0),
        "RTL_LAND_HI_M":   ("F32", 2.0, 10.0, 3.0),
        "RTL_LAND_LO_M":   ("F32", 0.5, 5.0, 2.0),
    }
    FIRST = RELEASED_COUNT + 8  # after the eight preflight entries

    def test_appended_after_the_preflight_entries_in_order(self):
        for n, pid in enumerate(self.SPEC):
            self.assertEqual(self.INDEX[pid], self.FIRST + n, pid)
        self.assertGreaterEqual(len(REAL["params"]), self.FIRST + len(self.SPEC))

    def test_type_range_default(self):
        for pid, (t, lo, hi, d) in self.SPEC.items():
            p = self.P[pid]
            self.assertEqual((p["type"], p["min"], p["max"], p["default"]), (t, lo, hi, d), pid)

    def test_flags_and_proposed_ranges(self):
        for pid in self.SPEC:
            self.assertEqual(sorted(self.P[pid]["flags"]), ["LOCKED_WHEN_ARMED", "PERSISTED"])
            self.assertIn("proposed", self.P[pid]["range_why"], pid)

    def test_every_default_is_inside_its_range(self):
        for pid, (_, lo, hi, d) in self.SPEC.items():
            self.assertTrue(lo <= d <= hi, pid)

    def test_wall_range_is_under_the_firmware_timer_limit(self):
        # rtl_sm refuses a timer above 4000 s
        for pid in ("RTL_CLIMB_TMO_S", "RTL_WAIT_S", "RTL_ALIGN_MAX_S", "RTL_WALL_S",
                    "RTL_STUCK_S"):
            self.assertLessEqual(self.P[pid]["max"], 4000.0, pid)

    def test_land_heights_commit_together_in_one_group(self):
        g = {self.P[x]["group"] for x in ("RTL_LAND_HI_M", "RTL_LAND_LO_M")}
        self.assertEqual(len(g), 1)
        gid = g.pop()
        self.assertNotEqual(gid, 0)
        self.assertEqual(REAL["groups"][str(gid)]["name"], "RTL_LAND")
        self.assertEqual([p["id"] for p in REAL["params"] if p.get("group") == gid],
                         ["RTL_LAND_HI_M", "RTL_LAND_LO_M"])

    def test_land_defaults_and_ranges_leave_room_for_hi_above_lo(self):
        hi, lo = self.P["RTL_LAND_HI_M"], self.P["RTL_LAND_LO_M"]
        self.assertGreater(hi["default"], lo["default"])
        self.assertLessEqual(lo["min"], hi["min"])
        self.assertLessEqual(lo["max"], hi["max"])
        self.assertGreater(hi["max"], lo["min"])

    def test_only_the_land_pair_is_grouped(self):
        for pid in self.SPEC:
            if pid not in ("RTL_LAND_HI_M", "RTL_LAND_LO_M"):
                self.assertEqual(self.P[pid]["group"], 0, pid)


class TestFailsafeParams(unittest.TestCase):
    P = {p["id"]: p for p in REAL["params"]}
    INDEX = {p["id"]: i for i, p in enumerate(REAL["params"])}
    FIRST = RELEASED_COUNT + 8 + 9  # after the preflight and the RTL entries
    ORDER = ["FS_ACT_RC", "FS_ACT_GCS", "FS_ACT_BATT", "FS_ACT_GPS", "FS_ACT_FENCE",
             "FS_HOLD_S", "FS_FLY_X_M", "FS_FLY_Y_S", "FS_FLY_Z_M",
             "FS_ALLOW_RC", "FS_ALLOW_GCS", "FS_ALLOW_BATT", "FS_ALLOW_GPS", "FS_ALLOW_FENCE"]
    # failsafe_action values (the dialect enum): WARN 0, HOLD 1, LAND 2, RTL 3, RTL_LAND 4
    DEFAULT = {"FS_ACT_RC": 4, "FS_ACT_GCS": 0, "FS_ACT_BATT": 2, "FS_ACT_GPS": 0,
               "FS_ACT_FENCE": 0}
    # the allowed set per event: bit n = action n (rtl-triggers.md 8.3)
    ALLOW = {"RC": {1, 2, 4}, "GCS": {0, 1, 2, 3, 4}, "BATT": {0, 2, 4}, "GPS": {0, 2},
             "FENCE": {0, 1, 2, 3, 4}}

    def test_appended_after_the_rtl_entries_in_order(self):
        for n, pid in enumerate(self.ORDER):
            self.assertEqual(self.INDEX[pid], self.FIRST + n, pid)
        self.assertEqual(len(REAL["params"]), self.FIRST + len(self.ORDER))

    def test_action_params_are_u8_enums_with_the_agreed_defaults(self):
        for pid, d in self.DEFAULT.items():
            p = self.P[pid]
            self.assertEqual((p["type"], p["min"], p["max"], p["default"]), ("U8", 0, 4, d), pid)
            self.assertEqual(sorted(p["flags"]), ["LOCKED_WHEN_ARMED", "PERSISTED"])
            self.assertEqual(p["group"], 0)

    def test_the_action_range_is_the_whole_enum(self):
        names = {e["name"]: e["value"] for e in DIALECT["enums"]["failsafe_action"]["entries"]}
        self.assertEqual(max(names.values()), self.P["FS_ACT_RC"]["max"])

    def test_every_default_is_an_allowed_action_of_its_event(self):
        for ev, allowed in self.ALLOW.items():
            self.assertIn(self.DEFAULT["FS_ACT_" + ev], allowed, ev)

    def test_allow_masks_are_read_only_and_match_the_matrix(self):
        for ev, allowed in self.ALLOW.items():
            p = self.P["FS_ALLOW_" + ev]
            mask = sum(1 << a for a in allowed)
            self.assertEqual((p["type"], p["min"], p["max"], p["default"]), ("U8", 0, 31, mask), ev)
            self.assertEqual(p["flags"], ["READ_ONLY"])
            self.assertEqual(p["group"], 0)

    def test_hold_time(self):
        p = self.P["FS_HOLD_S"]
        self.assertEqual((p["type"], p["min"], p["max"], p["default"]), ("F32", 5.0, 120.0, 20.0))

    def test_fly_away_guard_is_one_group_with_z_room_above_x(self):
        ids = ["FS_FLY_X_M", "FS_FLY_Y_S", "FS_FLY_Z_M"]
        g = {self.P[i]["group"] for i in ids}
        self.assertEqual(len(g), 1)
        gid = g.pop()
        self.assertNotEqual(gid, 0)
        self.assertEqual(REAL["groups"][str(gid)]["name"], "FS_FLY")
        self.assertEqual([p["id"] for p in REAL["params"] if p.get("group") == gid], ids)
        x, y, z = (self.P[i] for i in ids)
        self.assertEqual((x["default"], y["default"], z["default"]), (30.0, 10.0, 60.0))
        self.assertGreater(z["default"], x["default"])
        self.assertGreater(z["max"], x["min"])
        for p in (x, y, z):
            self.assertEqual(sorted(p["flags"]), ["LOCKED_WHEN_ARMED", "PERSISTED"])
            self.assertIn("proposed", p["range_why"])

    def test_ranges_proposed_where_not_agreed(self):
        for pid in ("FS_HOLD_S", "FS_FLY_X_M", "FS_FLY_Y_S", "FS_FLY_Z_M"):
            self.assertIn("proposed", self.P[pid]["range_why"], pid)


class TestPreflight(unittest.TestCase):
    P = {p["id"]: p for p in REAL["params"]}
    INDEX = {p["id"]: i for i, p in enumerate(REAL["params"])}
    # id: (type, min, max, default)
    SPEC = {
        "PRE_CHK_EN":     ("U32", 0, 0x3FF, 0x3FF),
        "PRE_LEVEL_WARN": ("F32", 1.0, 20.0, 5.0),
        "PRE_LEVEL_FAIL": ("F32", 5.0, 30.0, 15.0),
        "PRE_ACC_WARN":   ("F32", 0.2, 3.0, 1.0),
        "PRE_ACC_FAIL":   ("F32", 0.5, 5.0, 2.5),
        "PRE_STILL_DPS":  ("F32", 0.2, 5.0, 0.5),
        "PRE_GPS_SATS":   ("U8", 4, 20, 6),
        "PRE_GPS_HACC_M": ("F32", 1.0, 50.0, 5.0),
    }

    def test_type_range_default(self):
        for pid, (t, lo, hi, d) in self.SPEC.items():
            p = self.P[pid]
            self.assertEqual((p["type"], p["min"], p["max"], p["default"]), (t, lo, hi, d), pid)

    def test_flags_and_wire_index(self):
        for n, pid in enumerate(self.SPEC):
            self.assertEqual(self.INDEX[pid], RELEASED_COUNT + n, pid)
            self.assertEqual(sorted(self.P[pid]["flags"]), ["LOCKED_WHEN_ARMED", "PERSISTED"])

    def test_ranges_are_marked_proposed(self):
        for pid in self.SPEC:
            self.assertIn("proposed", self.P[pid]["range_why"], pid)

    def test_pairs_commit_together_in_one_group(self):
        g = {self.P[x]["group"] for x in ("PRE_LEVEL_WARN", "PRE_LEVEL_FAIL",
                                          "PRE_ACC_WARN", "PRE_ACC_FAIL")}
        self.assertEqual(len(g), 1)
        gid = g.pop()
        self.assertNotEqual(gid, 0)
        self.assertEqual(REAL["groups"][str(gid)]["name"], "PREFLIGHT")
        # no other entry joins the group
        self.assertEqual([p["id"] for p in REAL["params"] if p.get("group") == gid],
                         ["PRE_LEVEL_WARN", "PRE_LEVEL_FAIL", "PRE_ACC_WARN", "PRE_ACC_FAIL"])

    def test_defaults_satisfy_warn_not_above_fail(self):
        for w, f in (("PRE_LEVEL_WARN", "PRE_LEVEL_FAIL"), ("PRE_ACC_WARN", "PRE_ACC_FAIL")):
            self.assertLessEqual(self.P[w]["default"], self.P[f]["default"])
            # and the ranges leave room for a legal pair at both ends
            self.assertLessEqual(self.P[w]["min"], self.P[f]["min"])
            self.assertLessEqual(self.P[w]["max"], self.P[f]["max"])

    def test_default_mask_is_every_defined_check(self):
        e = {x["name"]: x["value"] for x in DIALECT["enums"]["preflight_check"]["entries"]}
        every = 0
        for v in e.values():
            every |= v
        self.assertEqual(self.P["PRE_CHK_EN"]["default"], every)
        self.assertEqual(self.P["PRE_CHK_EN"]["max"], every)

    def _switchable_rows(self):
        import re
        doc = DIALECT["enums"]["preflight_check"]["doc"]
        rows = re.findall(r"(\d+) ([A-Z]+) (yes|no)\b", doc.split("Bit, check, SWITCHABLE:")[1])
        return {name: (int(bit), ans) for bit, name, ans in rows}

    def test_enum_is_the_one_place_for_the_switchable_set(self):
        rows = self._switchable_rows()
        enum = {x["name"]: x["value"] for x in DIALECT["enums"]["preflight_check"]["entries"]}
        self.assertEqual({k: 1 << v[0] for k, v in rows.items()},
                         {k: v for k, v in enum.items() if k != "NONE"})
        self.assertEqual({k for k, v in rows.items() if v[1] == "yes"},
                         {"LEVEL", "STILL", "BARO", "RC", "GPS"})
        self.assertNotIn("undecided", DIALECT["enums"]["preflight_check"]["doc"])

    def test_fixed_mask_matches_the_non_switchable_rows(self):
        rows = self._switchable_rows()
        fixed = 0
        for name, (bit, ans) in rows.items():
            if ans == "no":
                fixed |= 1 << bit
        masks = {x["name"]: x["value"] for x in DIALECT["enums"]["preflight_mask"]["entries"]}
        self.assertEqual(masks["FIXED"], fixed)
        self.assertEqual(fixed, 0x247)
        # a fixed bit is never switchable, so the default (all on) already contains it
        self.assertEqual(self.P["PRE_CHK_EN"]["default"] & fixed, fixed)
        self.assertEqual(int(nl.PreflightMask.FIXED), 0x247)

    def test_param_doc_states_the_fixed_rule(self):
        d = self.P["PRE_CHK_EN"]["doc"]
        for words in ("stored | PRE_CHK_FIXED", "FIXED", "EFFECTIVE", "chk_off"):
            self.assertIn(words, d)

    def test_raw_words(self):
        self.assertEqual(catalog.raw_u32("U32", 0x3FF), 0x3FF)
        self.assertEqual(catalog.raw_u32("U8", 6), 6)
        self.assertEqual(catalog.raw_u32("F32", 0.5), struct.unpack("<I", struct.pack("<f", 0.5))[0])


class TestRangesAreNotLoopOff(unittest.TestCase):
    def test_kp_minimum_cannot_turn_the_loop_off(self):
        for p in REAL["params"]:
            if p["id"].endswith("_KP"):
                self.assertGreaterEqual(p["min"], 0.25 * p["default"] * 0.999999, p["id"])
                self.assertGreater(p["min"], 0, p["id"])

    def test_gyro_lpf_is_below_16_hz_cutoff_time_constant(self):
        for p in REAL["params"]:
            if p["id"].startswith("GLPF_"):
                self.assertLessEqual(p["max"], 0.01, p["id"])


class TestGainCap(unittest.TestCase):
    """ashu's decision (relayed by the coordinator, 2026-11-26): a firmware refuses any
    gain above 10x the compiled value."""
    def by(self):
        return {p["id"]: p for p in REAL["params"]}

    def test_every_gain_is_at_most_10x_its_default(self):
        b = self.by()
        for ax in ("ROLL", "PITCH", "YAW"):
            for k in ("KP", "KI", "KD"):
                p = b[f"RATE_{ax}_{k}"]
                if p["default"] > 0:
                    self.assertLessEqual(p["max"], 10 * p["default"] * 1.000001, p["id"])
                    self.assertGreaterEqual(p["max"], p["default"], p["id"])
            a = b[f"ANG_{ax}_KP"]
            self.assertLessEqual(a["max"], 10 * a["default"] * 1.000001, a["id"])

    def test_zero_default_gains_keep_a_small_max(self):
        b = self.by()
        for ax in ("ROLL", "PITCH", "YAW"):
            kff = b[f"RATE_{ax}_KFF"]
            self.assertEqual(kff["default"], 0)
            self.assertLessEqual(kff["max"], 10 * b[f"RATE_{ax}_KP"]["default"] * 1.000001)
            self.assertGreater(kff["max"], 0)
        self.assertEqual(b["RATE_YAW_KD"]["max"], b["RATE_ROLL_KD"]["max"])

    def test_no_gain_range_is_the_old_typo_envelope(self):
        for p in REAL["params"]:
            if p["id"].startswith(("RATE_", "ANG_")):
                self.assertLess(p["max"], 31, p["id"])
                if p["id"].startswith("RATE_"):
                    self.assertLessEqual(p["max"], 0.1, p["id"])


class TestRawWords(unittest.TestCase):
    def test_small_ints_are_zero_padded_not_sign_extended(self):
        self.assertEqual(catalog.raw4("I8", -1), b"\xff\0\0\0")
        self.assertEqual(catalog.raw_u32("I8", -1), 0xFF)
        self.assertEqual(catalog.raw_u32("U16", 0x1234), 0x1234)
        self.assertEqual(catalog.raw_u32("I16", -2), 0xFFFE)

    def test_f32_is_the_ieee_pattern(self):
        self.assertEqual(catalog.raw_u32("F32", 1.0), 0x3F800000)
        self.assertEqual(catalog.raw_u32("F32", -0.0), 0x80000000)

    def test_i32_min(self):
        self.assertEqual(catalog.raw_u32("I32", -2**31), 0x80000000)


class TestValidatorRejects(unittest.TestCase):
    def has(self, e, text):
        self.assertTrue(any(text in x for x in e), e)

    def test_ok(self):
        self.assertEqual(errs(entry()), [])

    def test_empty(self):
        self.has(catalog.validate_params(cat()), "no entries")

    def test_duplicate_id(self):
        self.has(errs(entry(), entry()), "duplicate")

    def test_id_too_long(self):
        self.has(errs(entry(id="A" * 17)), "17 characters")

    def test_id_exactly_16_ok(self):
        self.assertEqual(errs(entry(id="A" * 16)), [])

    def test_id_charset(self):
        for bad in ("lower", "1ABC", "A-B", "", "A B"):
            self.has(errs(entry(id=bad)), "id must match")

    def test_bad_type(self):
        self.has(errs(entry(type="F64")), "type")

    def test_min_above_max(self):
        self.has(errs(entry(min=2.0, max=1.0)), "above max")

    def test_default_outside(self):
        self.has(errs(entry(default=1.5)), "outside")
        self.has(errs(entry(default=-0.1)), "outside")

    def test_bounds_inclusive(self):
        self.assertEqual(errs(entry(default=0.0)), [])
        self.assertEqual(errs(entry(default=1.0)), [])

    def test_non_finite(self):
        for bad in (math.nan, math.inf, -math.inf):
            self.has(errs(entry(min=bad)), "finite")
            self.has(errs(entry(max=bad)), "finite")
            self.has(errs(entry(default=bad)), "finite")

    def test_f32_overflow(self):
        self.has(errs(entry(max=1e300, default=1.0)), "finite")

    def test_int_out_of_type(self):
        self.has(errs(entry(type="U8", min=0, max=256, default=1)), "U8")
        self.has(errs(entry(type="I8", min=-129, max=0, default=0)), "I8")

    def test_int_type_takes_no_float(self):
        self.has(errs(entry(type="U8", min=0, max=1, default=0.5)), "U8")

    def test_bool_is_not_a_number(self):
        self.has(errs(entry(type="U8", min=0, max=1, default=True)), "U8")

    def test_needs_doc_and_range_why(self):
        self.has(errs(entry(range_why="")), "range_why")
        self.has(errs(entry(doc=" ")), "doc")

    def test_unknown_flag(self):
        self.has(errs(entry(flags=["NOPE"])), "unknown flag")

    def test_undeclared_group(self):
        self.has(errs(entry(group=3)), "not declared")

    def test_group_id_range(self):
        g = {"0": {"name": "x", "doc": "d"}}
        self.has(errs(entry(), groups=g), "1..255")

    def test_group_without_member(self):
        g = {"1": {"name": "x", "doc": "d"}}
        self.has(errs(entry(), groups=g), "no member")

    def test_group_straddling_locked(self):
        g = {"1": {"name": "x", "doc": "d"}}
        e = errs(entry(id="A", group=1, flags=["LOCKED_WHEN_ARMED"]),
                 entry(id="B", group=1, flags=[]), groups=g)
        self.has(e, "mix LOCKED_WHEN_ARMED")

    def test_group_with_read_only_member(self):
        g = {"1": {"name": "x", "doc": "d"}}
        self.has(errs(entry(id="A", group=1, flags=["READ_ONLY"]), groups=g), "read-only")

    def test_crc_entry_shape(self):
        self.has(errs(entry(type="U32", min=0, max=5, default="@table_crc", flags=["READ_ONLY"])),
                 "spans")
        self.has(errs(entry(type="U32", min=0, max=0xFFFFFFFF, default="@table_crc")), "READ_ONLY")

    def test_too_many_entries(self):
        many = [entry(id=f"P{i}") for i in range(catalog.COUNT_MAX + 1)]
        self.has(catalog.validate_params(cat(*many)), "u16")


V = list(struct.pack("<f", 1.0)) + [0] * 4


class TestWire(unittest.TestCase):
    def test_capability_bit(self):
        self.assertEqual(int(nl.Capability.PARAMS), 8)

    def test_param_value_flags_are_an_extension(self):
        a = nl.ParamValue(param_id="X", value=V, type=9, index=0, count=1, generation=0)
        b = nl.ParamValue(param_id="X", value=V, type=9, index=0, count=1, generation=0, flags=3)
        self.assertEqual(nl.ParamValue.unpack(b.pack()).flags, 3)
        # a parser that predates the field still reads the base fields
        self.assertEqual(nl.ParamValue.unpack(a.pack()).flags, 0)

    def test_param_set_acks_and_defers(self):
        out = []
        h = nl.Handlers(send=out.append, sysid=1, compid=1,
                        on_param_set=lambda f, m: nl.CommandResult.DENIED)
        nl.Parser(h).push(nl.encode(nl.ParamSet(target_sys=0, target_comp=0, param_id="X", type=9, value=V, req_seq=7)))
        got = []
        nl.Parser(nl.Handlers(on_command_ack=lambda f, m: got.append(m))).push(out[0])
        self.assertEqual((got[0].command, got[0].req_seq, got[0].result),
                         (nl.ParamSet.MSGID, 7, nl.CommandResult.DENIED))

    def test_param_set_without_req_seq_still_sets(self):
        got = []
        h = nl.Handlers(send=lambda b: None, on_param_set=lambda f, m: got.append(m))
        # an old GCS never sends req_seq: the frame is shorter, the field reads 0
        nl.Parser(h).push(nl.encode(nl.ParamSet(target_sys=0, target_comp=0, param_id="X", type=9, value=V)))
        self.assertEqual(got[0].req_seq, 0)

    def test_param_commit_roundtrip(self):
        m = nl.CmdParamCommit(req_seq=3, op=1, group=4)
        r = nl.CmdParamCommit.unpack(m.pack())
        self.assertEqual((r.req_seq, r.op, r.group), (3, 1, 4))

    def test_param_commit_is_acked(self):
        out = []
        h = nl.Handlers(send=out.append, on_cmd_param_commit=lambda f, m: None)
        nl.Parser(h).push(nl.encode(nl.CmdParamCommit(req_seq=9, op=0, group=0)))
        self.assertEqual(len(out), 1)

    def test_notch_autoband_is_acked(self):
        out = []
        h = nl.Handlers(send=out.append, on_cmd_notch_autoband=lambda f, m: None)
        nl.Parser(h).push(nl.encode(nl.CmdNotchAutoband(req_seq=9)))
        self.assertEqual(len(out), 1)


if __name__ == "__main__":
    unittest.main()
