# Focal-coded lens selection (f/1.6 – f/32 → 16 – 320 mm)

2026-12-06 · Status: draft, awaiting approval

## Intent and why

Today the firmware selects the lens entry from a static aperture table
(`AP_SEL` in `src/lens_cfg.c`, f/2.5–f/5.6 → entry 0–7) whose mapping the user
cannot remember; the entries themselves are written into flash by the Windows
updater (lens_cfg block). The stock Techart firmware instead keys the lens to
the *focal length* — but its lookup table (50 mm → F5.0, 28 mm → F2.8, …) is
just as hard to memorize.

The decision: selection codes derived from focal length by a rule anyone can
do in their head — **set the camera's aperture to focal ÷ 10** — and the
whole lens table becomes **compile-time data in the firmware image**, not
flash written by the updater. The updater reverts to a plain flashing tool.

No boot shot is needed (unlike stock): the selection is read live from the
body's aperture command on message 0x1B, and committed as today.

## Goals

- One rule to remember: dial focal ÷ 10 (snapped to the third-stop series).
- Full coverage: f/1.4 … f/32 (**28** third-stop codes) ↔ 14 mm … 320 mm.
- 27 preset lens entries, generated offline by `tools/gen_optical.py`
  (auto exit pupil per focal), compiled into the image.
- No lens_cfg flash block, no updater lens editor, no PC needed to switch
  lenses or set focal length.

## Non-goals

- No boot calibration shot (stock's mechanism) — not needed, the aperture
  command is an input channel we read directly.
- No runtime lens editing from the camera.
- Removing `cfg.c` entirely — `CFG_TYPE_LENS` (last selected entry) stays.

## Anti-goals (failure modes)

- Dial values silently switching lenses while shooting → unacceptable; the
  whole dial is selection space by design, so this is inherent and must be
  *documented* loudly (the dial is no longer an exposure channel).
- A collision (two entries on one code) resolved silently → must be visible
  at build time.

## Approaches considered

1. **Static AP_SEL kept, mapping printed in docs** — rejected: user still
   has to look the mapping up; the complaint is unresolved.
2. **Stock-style boot shot** — rejected: adds a step; our input channel
   needs no measuring step at all.
3. **Per-entry select_av written by updater** (earlier plan A) — superseded
   by the user's decision to go fully compile-time; drops the updater path.
4. **Chosen: 28 compile-time presets, code = third-stop nearest focal/10.**

## The design

### Selection codes

Third-stop series f/1.4 … f/32 (28 values; APEX values as the logged body
sends them, same encoding as today's `AP_SEL` — 2/3 stop = 0xAA not 0xAB):

    1.4 1.6 1.8 2 2.2 2.5 2.8 3.2 3.5 4 4.5 5 5.6 6.3 7.1 8 9 10 11 13 14 16 18 20 22 25 28 32

Entry for focal *f* is selected by the nearest series value to f/10
(14→1.4, 28→2.8, 50→5.0, 90→9.0, 105→10, 320→32). The table is indexed by
code, not by focal, so collisions are impossible by construction; a user
editing focals must keep each entry's focal within ±(nearest-code tolerance)
of its slot — a `_Static_assert`-style build-time check in the generator
(or a compile-time check in C) verifies focal/10 rounds to the slot's code
and fails the build otherwise.

### Data

- New generated header (e.g. `src/lens_table.h`), produced by
  `tools/gen_optical.py --table`, replacing `lens_cfg_optical.h` /
  flash block: 28 entries of `{ focal_mm, name[64], optical[296] }`,
  ≈ 10 KB const in flash — fits the app region easily.
- Names default to `"14 mm"` …; exit pupil from `auto_xpd()`. A user edits
  the generated header (or generator args) and rebuilds — same workflow as
  README §4.4 constants.

### Firmware changes

- `src/lens_cfg.c`: drop the flash lens_cfg block (`lens_cfg_boot` reads
  `CFG_TYPE_LENS` only, falls back to a fixed default entry);
  `lens_cfg_request` matches the incoming 0x1B aperture against the table's
  per-entry `select_av` instead of `AP_SEL`.
- `src/emount.h`: **`EM_APERTURE_MAX` f/1.834 → f/1.2** (0x10AA; the code
  below the 14 mm entry's f/1.4, reserved as the hardware-version switch —
  see below);
  serves 0x05 pl[44]/pl[51], 0x08 pl[0..1], `EM_APERTURE_NOW` and the 0x05
  descriptor bytes) and
  **`EM_APERTURE_MIN` f/6.3 → f/32** (0x08 pl[2..3], 0x05 pl[52]) — the
  dial then reaches every code from f/1.2 up. Note the f/1.6 code sits
  *below* the old max: without this change 14 mm and 16 mm are unreachable
  (builder check finding, user picked option a).
- **Remove the back-to-wide-open-after-switch behaviour** (commit a400d85,
  `src/emount.c` ~1199–1211): the full removal set, per builder check —
  `em_ap_reset_due` (`emount.c:264, 1208`), `aperture_reset()`
  (`main.c:188–204, 2379–2380`), the `EM_APERTURE_NOW` template reset, and
  the dead `em_ap_manual()` (`emount.c:2323`). The dial is a channel, not
  exposure.
- **Remove the f/6.3 home-clear sentinel** (`lens_cfg.c:91`): no non-code
  dial value remains. Recalibration falls back to the updater (clear cfg)
  and the existing sane-range rejection at boot (`main.c:719`). User
  approved (option a).
- `lens_cfg_commit` / `lens_changed` / `CFG_TYPE_LENS` persistence stay;
  `lens_restart`'s f/6.3 comment block updates.
- `lens_cfg_hw_version()` (`main.c:738`, picks XDETECT behaviour) reads the
  flash block's hw_version — becomes a compile-time constant.
- Msg 0x07 lens ID is `base + idx` (`lens_cfg.c` ~149): rebase so the 28
  entries get distinct IDs (e.g. base + table index, documented).
- Flash lens_cfg block, `lens_cfg.h` struct and `LENS_CFG_N`-8 layout: retired.

### Tools changes

- `tools/gen_optical.py`: `--table` mode emits all 28 entries with the
  build-time focal/code check and the check word per optical file.
- `tools/win_updater/`: delete `LensConfig.cs` lens editor path and the
  `CfgAnchor` search; also delete `tools/win_updater/cfgblock.py` (release
  image slot check) — updater = plain image flasher.
- Host tests: update `tools/hosttest/shim.c:323–326` stubs,
  `test_emount.c:2366` and the `Makefile:100` link line for the new table.
- README: document the rule, the dial-is-a-channel warning, removal of
  wide-open reset and of the sentinel.

### Left to the builder

- Exact APEX u16 values for the 27 codes (same third-stop arithmetic the
  current table documents; verify two-thirds stop step = 0xAA from logs).
- Whether the default boot entry (no `CFG_TYPE_LENS` row) keys off the
  f/2.8 code (28 mm) or entry 0 — pick one, document it.
- 0x3F (lens name) message length handling for the 27 generated names.

## Constraints

- 128 KB flash; app region 0x5000–0x16000 (release); +9.8 KB const is fine.
- The A7 IV ignores type-1 slot B in 0x28 (`EM_SLOT_B_TYPE0`) — optical
  files follow `gen_optical.py` as today, unchanged.
- Debug vs release are separate object dirs (Makefile rule).

## Status of decisions

- Approach: user picked focal-coded selection, compile-time presets.
- f/1.6–f/32 coverage: user requested, then extended — **max down to
  f/1.4, one more code, 28 codes total (14–320 mm)**: user, final answer.
- Remove wide-open reset: user approved (option a).
- Remove home sentinel: user approved (option a).
- Max aperture down to the f/1.4 grid value: user picked option a; then
  extended one code further to f/1.2 as the reserved hardware-version
  switch code (user, mid-flight).
- Boot default entry: builder's call (pick and document, e.g. the 50 mm
  entry).
- Old `CFG_TYPE_LENS` rows: rekeyed fourcc, old row ignored, selection
  forgotten once on upgrade (assistant's call from the Fable review).
- `lens_cfg_hw_version()` becomes a **runtime setting**, not a constant:
  the dial gains one reserved code, **f/1.2** (0x10AA, below the 14 mm
  code), which is no lens.  Dialing f/1.2 and ending a capture toggles the
  hardware-version behaviour (v1 ↔ v2, the XDETECT shutdown path) and
  persists it as a cfg row.  The toggle re-arms only after the dial leaves
  f/1.2, so holding 1.2 across shots toggles once.  No preset is lost: the
  lens codes remain f/1.4–f/32 (14–320 mm).  Each release ships ONE image
  and the user switches on the camera (user decision, supersedes the
  two-image plan).
