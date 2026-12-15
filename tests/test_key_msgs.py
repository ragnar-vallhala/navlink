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

"""KEY_GEN, KEY_CLEAR and KEY_RESULT (spec 11.7): the wire layout, and that the
default strict-mode allow-list does NOT include them. A receiver takes them
unsealed only through an accept_unsecured hook that has checked the channel."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "generated", "python"))
import navlink_msgs as m  # noqa: E402

fails = 0


def check(c, what):
    global fails
    if not c:
        fails += 1
        print("FAIL:", what)


check((m.KeyGen.MSGID, m.KeyClear.MSGID, m.KeyResult.MSGID) == (12, 13, 14), "message ids")
check((m.KeyGen.WIRE_SIZE, m.KeyClear.WIRE_SIZE, m.KeyResult.WIRE_SIZE) == (33, 1, 39), "wire sizes")

g = m.KeyGen(version=1, gcs_random=list(range(32)))
b = g.pack()
check(len(b) == 33 and b[0] == 1 and b[1:] == bytes(range(32)), "KEY_GEN layout")
r = m.KeyGen.unpack(b)
check(r.version == 1 and list(r.gcs_random) == list(range(32)), "KEY_GEN round trip")

check(m.KeyClear(version=1).pack() == b"\x01", "KEY_CLEAR layout")

k = m.KeyResult(status=0, key_id=0xA1B2C3D4, window_left_s=37, key=list(range(100, 132)))
b = k.pack()
check(b[0] == 0 and b[1:5] == bytes([0xD4, 0xC3, 0xB2, 0xA1]) and b[5:7] == bytes([37, 0]), "KEY_RESULT header, little endian")
check(b[7:] == bytes(range(100, 132)), "KEY_RESULT key at offset 7")
r = m.KeyResult.unpack(b)
check(r.key_id == 0xA1B2C3D4 and r.window_left_s == 37 and list(r.key) == list(range(100, 132)), "KEY_RESULT round trip")

# A refusal carries an all-zero key. The sender zero-fills; the receiver must see zeros.
z = m.KeyResult.unpack(m.KeyResult(status=2, key_id=0, window_left_s=0, key=[0] * 32).pack())
check(z.status == 2 and not any(z.key), "refusal carries no key")

# On the wire a refusal is truncated (spec 5.6): trailing zeros are dropped, so the
# 32 zero key bytes do not travel. The receiver zero-fills back to a zero key.
w = m.KeyResult(status=2, key_id=0x01020304, window_left_s=9, key=[0] * 32).pack().rstrip(b"\x00")
check(len(w) == 6, "a refusal truncates (trailing zeros dropped) on the wire")
t = m.KeyResult.unpack(w)
check(t.status == 2 and t.key_id == 0x01020304 and t.window_left_s == 9 and not any(t.key),
      "a truncated refusal zero-extends to a zero key")
# A reply with no key and nothing else set is as short as the status byte.
t = m.KeyResult.unpack(b"\x03")
check(t.status == 3 and t.key_id == 0 and t.window_left_s == 0 and not any(t.key),
      "a one-byte KEY_RESULT zero-extends")

check(m.KeyStatus.OK == 0 and m.KeyStatus.WRONG_CHANNEL == 1 and m.KeyStatus.ARMED == 2 and
      m.KeyStatus.WINDOW_EXPIRED == 3 and m.KeyStatus.SESSION_LIVE == 4 and
      m.KeyStatus.BAD_VERSION == 5 and m.KeyStatus.ENTROPY_FAULT == 6 and
      m.KeyStatus.STORAGE_FAULT == 7, "KeyStatus values")

for mid in (12, 13, 14):
    check(mid not in m.UNSECURED_OK, f"msgid {mid} is not in the default unsecured allow-list")

print(f"key messages: {'PASS' if not fails else str(fails) + ' FAILED'}")
sys.exit(1 if fails else 0)
