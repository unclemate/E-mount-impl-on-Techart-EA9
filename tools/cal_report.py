#!/usr/bin/env python3
"""Print the calibration windows a debug-image dump recorded.

    python3 tools/cal_report.py dumps/proto.bin

The CAL page (page 26, displacing the old TRAC page) is written at each
10 s scoring window's close: word 2 is "CAL\\0", word 3 carries focal and
candidate, word 4 score and moves, word 5 aborts and retargets, word 6
flips and stops, word 7 the status (0 scored, 1 INVALID, 2 retry-exhausted).

    python3 tools/cal_report.py --selftest      build a synthetic dump, decode it
"""
import struct
import sys

PAGE = 64                     # 16 words -- the trail page stride
SLOT = 0x800                  # 32 pages per slot
MAGIC = 0x544F5250            # "PROT", src/trail.h EM_DIAG_MAGIC
FORMAT = 7                    # EM_DIAG_FORMAT (6: the pre-format-7 trail)
CAL_TAG = 0x004C4143          # "CAL\0"
STATUS = {0: "scored", 1: "INVALID", 2: "retries exhausted",
          3: "JOURNAL FULL -- the winner was NOT saved"}


def windows(blob):
    """Every CAL page in the dump, slot by slot."""
    slots = len(blob) // SLOT
    for s in range(slots):
        rows = blob[s * SLOT:(s + 1) * SLOT]
        for p in range(len(rows) // PAGE):
            w = struct.unpack_from("<16I", rows, p * PAGE)
            # Format 7 introduced the CAL page and format 8 left its layout
            # alone; an == match here dropped every page of a whole trail
            # generation once already (format 2).
            if w[0] == MAGIC and w[1] >= FORMAT and w[2] == CAL_TAG:
                yield s, {
                    "focal": w[3] & 0xFFFF,
                    "candidate": w[3] >> 16,
                    "score": w[4] & 0xFFFF,
                    "moves": w[4] >> 16,
                    "aborts": w[5] & 0xFFFF,
                    "retargets": w[5] >> 16,
                    "flips": w[6] & 0xFFFF,
                    "stops": w[6] >> 16,
                    "status": w[7],
                }


def report(blob):
    out = []
    for slot, w in windows(blob):
        out.append("slot %d: focal %3u mm candidate %u -> %s score %5u "
                   "(moves %u aborts %u retargets %u flips %u stops %u)"
                   % (slot, w["focal"], w["candidate"],
                      STATUS.get(w["status"], "?%d" % w["status"]),
                      w["score"], w["moves"], w["aborts"],
                      w["retargets"], w["flips"], w["stops"]))
    return out


def selftest():
    dump = bytearray(b"\xff" * SLOT)         # one erased slot
    # The CURRENT firmware format (trail.h EM_DIAG_FORMAT): the report must
    # keep reading the calibration windows as the trail bumps -- format 2
    # silently dropped every page once, and an == match would do it again.
    current = 8
    struct.pack_into("<16I", dump, 26 * PAGE,  # page 26, where lens_cal writes it
                     MAGIC, current, CAL_TAG,
                     35 | (2 << 16),
                     190 | (10 << 16),
                     2 | (1 << 16),
                     4 | (1 << 16),
                     0, 0, 0, 0, 0, 0, 0, 0, 0)
    lines = report(bytes(dump))
    assert len(lines) == 1, lines
    assert "focal  35 mm candidate 2 -> scored score   190" in lines[0], lines
    assert "(moves 10 aborts 2 retargets 1 flips 4 stops 1)" in lines[0], lines
    dump[26 * PAGE + 30] = 1                 # a torn word: still decodes
    assert len(report(bytes(dump))) == 1
    print("cal_report selftest OK")


def main():
    if "--selftest" in sys.argv:
        selftest()
        return
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    lines = report(open(sys.argv[1], "rb").read())
    if not lines:
        print("no calibration windows in this dump")
    for line in lines:
        print(line)


if __name__ == "__main__":
    main()
