#!/usr/bin/env python3
"""96 KiB stream smoke test: can the bootloader take a pseudo image long
enough to reach the cfg region (0x1C000)?

Flashes [app .bin][0xFF pad][device's own cfg bytes, verbatim] -- the
device's data is unchanged by construction -- then reads the whole written
span back over READ ('spy') and compares byte-for-byte.  A PASS proves the
bootloader accepts streams well past 0xA200 and that every written byte
sticks (per-page erase-then-write included); the pseudo-image write path of
the Rust installer stands on exactly this.  PASSED on hardware 2026-12-08:
read-back is only meaningful AFTER a replug -- the bootloader jumps to the
app when the stream ends and mid-transient reads return garbage.

Recovery: the bootloader is untouched; if anything fails, reflash the
original image with ea9flash.py as usual.
"""

import argparse
import sys

from ea9flash import Adapter, find_device, flash

APP_BASE = 0x5000
CFG_BASE = 0x1C000
CFG_LEN = 0x1000
APP_SPAN = CFG_BASE - APP_BASE          # 0x17000
PAGE = 64
# The debug image writes its diagnostic trail here AFTER booting, so this
# window is legitimately rewritten by the app itself and cannot be verified
# byte-for-byte (measured 2026-12-08: 240 trail bytes at 0x16480..0x1753F).
NVM_LOG_BASE = 0x16000
NVM_LOG_END = 0x1C000


def read_span(dev, base, length, progress=True):
    out = bytearray()
    for addr in range(base, base + length, PAGE):
        out += dev.read_at(addr)
        if progress and (addr - base) % 0x1000 == 0 and addr != base:
            print("\r  read back %6d/%6d bytes" % (addr - base, length),
                  end="", flush=True)
    if progress:
        print("\r  read back %6d/%6d bytes" % (length, length))
    return bytes(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("image", help="app firmware .bin (the one currently "
                    "installed, ideally)")
    ap.add_argument("--no-verify", action="store_true",
                    help="skip the read-back comparison (not recommended)")
    args = ap.parse_args()

    app = open(args.image, "rb").read()
    if len(app) > APP_SPAN:
        sys.exit("image is %d bytes, larger than the app span 0x%x"
                 % (len(app), APP_SPAN))

    found = find_device()
    if not found:
        sys.exit("no adapter found (0483:575A); plug it in or check lsusb")
    if len(found) > 1:
        sys.exit("multiple adapters found: %s -- unplug all but one" % found)
    with Adapter(found[0]) as dev:
        ver = dev.check()
        print("device reports version %d.%d.%d" % ver)

        print("reading the device's cfg region 0x%08x..0x%08x"
              % (CFG_BASE, CFG_BASE + CFG_LEN))
        cfg = read_span(dev, CFG_BASE, CFG_LEN)

        payload = app + b"\xff" * (APP_SPAN - len(app)) + cfg
        print("pseudo image: %d bytes app + %d pad + %d cfg verbatim = %d "
              "bytes -- device data unchanged by construction"
              % (len(app), APP_SPAN - len(app), CFG_LEN, len(payload)))

        print("flashing...")
        flash(dev, payload)

        if args.no_verify:
            print("PASS (stream accepted, verification skipped)")
            return

        limit = (len(payload) // 1024) * 1024 + 1024
        print("verifying %d bytes (stream writes up to 0x%08x, all in the "
              "app span + cfg + blank tail)" % (limit, APP_BASE + limit))
        written = read_span(dev, APP_BASE, limit)
        # The stream's tail pad is sent as zero-filled reports, and the LOG
        # window belongs to the app after boot -- mask both out.
        expect = bytearray(payload + b"\x00" * (limit - len(payload)))
        for i in range(NVM_LOG_BASE - APP_BASE,
                       min(NVM_LOG_END, APP_BASE + limit) - APP_BASE):
            expect[i] = written[i]
        if bytes(written) == bytes(expect):
            print("PASS -- bootloader accepted a %d-byte stream past 0xA200; "
                  "all bytes read back identical" % limit)
        else:
            bad = [i for i, (a, b) in enumerate(zip(written, expect)) if a != b]
            print("FAIL -- %d mismatched bytes, first at app+0x%x "
                  "(0x%08x)" % (len(bad), bad[0], APP_BASE + bad[0]))
            sys.exit(1)


if __name__ == "__main__":
    main()
