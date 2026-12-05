"""Tests for control/protocol.py: framing, checksum, parsing, sequence numbers.
No hardware. Run from the project folder:
    .\\.venv\\Scripts\\python.exe -m unittest discover -s tests -t . -v
"""
import unittest
from functools import reduce

from control import protocol as p

SAMPLES = [
    p.Drive(1, 450, 1, 400),
    p.Drive(65535, -1800, 0, 0),
    p.Manual(7, "L"),
    p.Stop(),
    p.Arm(),
    p.Disarm(),
    p.Telemetry(123456, "DRIVING", 451, -35, 2300, 500, 120, 80, -1, 200, -1, p.VETO_LEFT | p.VETO_HALL),
    p.Gps(98765, 1, 9, 120, 123456789, 780000000, 703, 520),
]


def ref_xor(text: str) -> int:
    """Independent reference implementation of the checksum."""
    return reduce(lambda a, b: a ^ b, (ord(c) for c in text), 0)


def raw_line(payload: str) -> bytes:
    """A line with a CORRECT checksum around an arbitrary payload (to test content validation)."""
    return f"{payload}*{ref_xor(payload):02X}\n".encode()


class ChecksumTests(unittest.TestCase):
    def test_known_values(self):
        self.assertEqual(p.frame("ARM"), b"ARM*5E\n")
        self.assertEqual(p.frame("S"), b"S*53\n")
        self.assertEqual(p.frame("DISARM"), b"DISARM*00\n")

    def test_matches_reference_for_every_sample(self):
        for msg in SAMPLES:
            payload = msg.payload()
            self.assertEqual(p.checksum(payload), ref_xor(payload))
            self.assertEqual(msg.encode(), f"{payload}*{ref_xor(payload):02X}\n".encode())

    def test_checksum_is_two_uppercase_hex_digits(self):
        for msg in SAMPLES:
            line = msg.encode().decode().rstrip("\n")
            self.assertEqual(line[-3], "*")
            self.assertRegex(line[-2:], r"^[0-9A-F]{2}$")


class RoundTripTests(unittest.TestCase):
    def test_every_message_survives_encode_decode(self):
        for msg in SAMPLES:
            self.assertEqual(p.decode_line(msg.encode()), msg, msg)

    def test_accepts_crlf_and_str_and_bytearray(self):
        line = p.Drive(5, 100, 1, 300).encode()
        expect = p.Drive(5, 100, 1, 300)
        self.assertEqual(p.decode_line(line.rstrip(b"\n") + b"\r\n"), expect)
        self.assertEqual(p.decode_line(line.decode()), expect)
        self.assertEqual(p.decode_line(bytearray(line)), expect)

    def test_limits_are_accepted(self):
        for msg in (p.Drive(0, -p.HDG_ABS_MAX, 0, 0),
                    p.Drive(p.SEQ_MOD - 1, p.HDG_ABS_MAX, p.SPD_MAX, p.TTL_MAX_MS),
                    p.Telemetry(p.MS_MAX, "FAULT", 0, 0, 0, 0, -1, -1, -1, -1, -1, p.VETO_MAX)):
            self.assertEqual(p.decode_line(msg.encode()), msg)


class CorruptionTests(unittest.TestCase):
    def test_every_single_character_error_is_rejected(self):
        """XOR catches ANY one-character change. Try 'Z' and '0' at every position of every sample."""
        for msg in SAMPLES:
            line = msg.encode().decode().rstrip("\n")
            for i in range(len(line)):
                for repl in ("Z", "0"):
                    if line[i] == repl:
                        continue
                    bad = line[:i] + repl + line[i + 1:]
                    with self.assertRaises(p.ProtocolError, msg=f"{bad!r} was accepted"):
                        p.decode_line(bad)

    def test_every_truncation_is_rejected(self):
        for msg in SAMPLES:
            line = msg.encode().decode().rstrip("\n")
            for n in range(len(line)):
                with self.assertRaises(p.ProtocolError, msg=f"{line[:n]!r} was accepted"):
                    p.decode_line(line[:n])

    def test_checksum_error_is_a_checksum_error(self):
        with self.assertRaises(p.ChecksumError):
            p.decode_line("D,1,450,1,400*00")

    def test_lowercase_or_short_or_missing_checksum(self):
        good = p.Drive(1, 450, 1, 400).encode().decode().rstrip("\n")
        for bad in (good[:-2] + good[-2:].lower() if good[-2:].lower() != good[-2:] else None,
                    good[:-3], good + "0", "", "*", "*00", "S*5", "S*5G"):
            if bad is None:
                continue
            with self.assertRaises(p.ProtocolError, msg=repr(bad)):
                p.decode_line(bad)

    def test_garbage_and_binary(self):
        for bad in (b"\x00\x01\x02", b"\xff\xfe", b"hello world", b"D,1,2*", b"\n", b"   "):
            with self.assertRaises(p.ProtocolError, msg=repr(bad)):
                p.decode_line(bad)

    def test_overlong_line(self):
        with self.assertRaises(p.FormatError):
            p.decode_line(raw_line("D,1,450,1,400" + "0" * 200))

    def test_known_limit_swap_of_two_characters_is_not_caught_by_xor(self):
        """Documented weakness: swapping two characters keeps the XOR. Field validation is the
        second line of defence; this test pins the behaviour so nobody 'fixes' it by accident."""
        good = "D,12,450,1,400"
        swapped = "D,21,450,1,400"          # seq digits swapped -> same XOR
        self.assertEqual(ref_xor(good), ref_xor(swapped))
        self.assertEqual(p.decode_line(raw_line(swapped)), p.Drive(21, 450, 1, 400))


class ContentValidationTests(unittest.TestCase):
    """Correct checksum, wrong content: must still be rejected."""

    def test_format_errors(self):
        for payload in ("", "X,1,2", "D,1,2,3", "D,1,2,3,4,5", "D,1,abc,1,400", "D,1,1.5,1,400",
                        "D, 1,450,1,400", "D,1,+450,1,400", "D,1,4_5,1,400", "D,1,1e3,1,400",
                        "D,,450,1,400", "M,1", "M,1,X", "M,1,FF", "M,1,l", "S,1", "ARM,1", "DISARM,0",
                        "T,1,BOGUS,0,0,0,0,0,0,0,0,0,0", "T,1,IDLE,0,0,0,0,0,0,0,0,0",
                        "G,1,1,5,100,1,2,3", "d,1,450,1,400", "D,1,450,1,400,", "A*B"):
            with self.assertRaises(p.ProtocolError, msg=repr(payload)):
                p.decode_line(raw_line(payload))

    def test_range_errors(self):
        for payload in ("D,-1,450,1,400", "D,65536,450,1,400", "D,1,450,101,400", "D,1,450,-1,400",
                        "D,1,450,1,-1", "D,1,450,1,2001", "D,1,3600001,1,400",
                        "T,4294967296,IDLE,0,0,0,0,0,0,0,0,0,0", "T,1,IDLE,0,0,0,0,-2,0,0,0,0,0",
                        "T,1,IDLE,0,0,0,0,1000,0,0,0,0,0", "T,1,IDLE,0,0,0,0,0,0,0,0,0,128",
                        "G,1,1,5,100,900000001,0,0,0", "G,1,1,5,100,0,0,3600,0", "G,1,1,5,100,0,0,-2,0",
                        "G,1,9,5,100,0,0,0,0"):
            with self.assertRaises(p.RangeError, msg=repr(payload)):
                p.decode_line(raw_line(payload))

    def test_ttl_cannot_exceed_two_seconds(self):
        """A stuck laptop must not be able to schedule a long-lived 'go'."""
        with self.assertRaises(p.RangeError):
            p.decode_line(raw_line(f"D,1,0,1,{p.TTL_MAX_MS + 1}"))


class SeqTrackerTests(unittest.TestCase):
    def test_first_message_accepted_even_if_not_zero(self):
        t = p.SeqTracker()
        self.assertTrue(t.accept(500))
        self.assertEqual(t.last, 500)

    def test_duplicate_rejected(self):
        t = p.SeqTracker()
        self.assertTrue(t.accept(3))
        self.assertFalse(t.accept(3))

    def test_old_rejected_and_state_unchanged(self):
        t = p.SeqTracker()
        t.accept(10)
        self.assertFalse(t.accept(9))
        self.assertFalse(t.accept(0))
        self.assertEqual(t.last, 10)

    def test_gap_accepted(self):
        t = p.SeqTracker()
        t.accept(10)
        self.assertTrue(t.accept(15))      # 11-14 were lost on the wire

    def test_wraps_around(self):
        t = p.SeqTracker()
        t.accept(65534)
        self.assertTrue(t.accept(65535))
        self.assertTrue(t.accept(0))
        self.assertTrue(t.accept(1))
        self.assertFalse(t.accept(65535))  # now 2 steps in the past

    def test_half_range_boundary(self):
        t = p.SeqTracker()
        t.accept(0)
        self.assertTrue(t.accept(32767))
        t.reset()
        t.accept(0)
        self.assertFalse(t.accept(32768))

    def test_reset_allows_restarted_sender(self):
        t = p.SeqTracker()
        t.accept(5000)
        self.assertFalse(t.accept(0))      # a restarted laptop is locked out ...
        t.reset()                          # ... until ARM resets the tracker
        self.assertTrue(t.accept(0))

    def test_out_of_order_stream(self):
        t = p.SeqTracker()
        accepted = [s for s in (1, 2, 2, 1, 4, 3, 5, 5, 4) if t.accept(s)]
        self.assertEqual(accepted, [1, 2, 4, 5])

    def test_counter_wraps(self):
        c = p.SeqCounter(65534)
        self.assertEqual([c.next() for _ in range(4)], [65534, 65535, 0, 1])


class FramerTests(unittest.TestCase):
    def test_split_across_chunks(self):
        stream = p.Drive(1, 450, 1, 400).encode() + p.Stop().encode()
        for step in (1, 2, 3, 7, len(stream)):
            f = p.LineFramer()
            lines = []
            for i in range(0, len(stream), step):
                lines += f.feed(stream[i:i + step])
            self.assertEqual([p.decode_line(x) for x in lines], [p.Drive(1, 450, 1, 400), p.Stop()])

    def test_partial_line_is_held(self):
        f = p.LineFramer()
        self.assertEqual(f.feed(b"D,1,450"), [])
        self.assertEqual(len(f.feed(b",1,400*XX\n")), 1)

    def test_crlf_and_blank_lines(self):
        f = p.LineFramer()
        self.assertEqual(f.feed(b"\r\n\n S*53\r\n\n"), [b" S*53"])

    def test_overlong_line_is_dropped_and_next_line_survives(self):
        f = p.LineFramer(max_len=40)
        out = f.feed(b"A" * 100)                 # no newline yet, already too long
        out += f.feed(b"A" * 50 + b"\n")         # tail of the junk line
        out += f.feed(p.Stop().encode())
        self.assertEqual(out, [b"S*53"])
        self.assertEqual(f.overflows, 1)

    def test_overlong_line_with_newline_in_one_chunk(self):
        f = p.LineFramer(max_len=40)
        out = f.feed(b"A" * 100 + b"\n" + p.Arm().encode())
        self.assertEqual(out, [b"ARM*5E"])
        self.assertEqual(f.overflows, 1)

    def test_binary_junk_does_not_break_following_messages(self):
        f = p.LineFramer()
        lines = f.feed(b"\x00\xff\x13junk\n" + p.Arm().encode())
        decoded = []
        for ln in lines:
            try:
                decoded.append(p.decode_line(ln))
            except p.ProtocolError:
                pass
        self.assertEqual(decoded, [p.Arm()])


class PipelineTests(unittest.TestCase):
    """framer -> decoder -> tracker, as the firmware model will use them."""

    def test_noisy_duplicated_reordered_stream(self):
        d = lambda s: p.Drive(s, 100 * s, 1, 400)
        good = [d(1), d(2), d(2), d(1), d(4), d(3), d(5)]
        wire = b"".join(m.encode() for m in good)
        n = len(good[0].encode()) + len(good[1].encode())
        wire = wire[:n] + b"\x00\xffZZ\n" + wire[n:]            # noise line between two messages
        bad = d(6).encode().replace(b"600", b"601")             # corrupted copy of seq 6
        wire += bad + d(7).encode()[:-4]                        # corrupted + truncated, no newline
        framer, tracker, accepted = p.LineFramer(), p.SeqTracker(), []
        for i in range(0, len(wire), 5):
            for ln in framer.feed(wire[i:i + 5]):
                try:
                    msg = p.decode_line(ln)
                except p.ProtocolError:
                    continue
                if tracker.accept(msg.seq):
                    accepted.append(msg.seq)
        self.assertEqual(accepted, [1, 2, 4, 5])


if __name__ == "__main__":
    unittest.main()
