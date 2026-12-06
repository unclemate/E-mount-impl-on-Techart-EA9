# Focal-coded lens selection Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the AP_SEL aperture table and updater-written lens_cfg flash block with 28 compile-time lens presets (14–320 mm) selected by the camera's aperture dial at focal ÷ 10 (nearest third stop, f/1.4–f/32).

**Architecture:** A generator (`gen_optical.py --table`) emits `src/lens_table.c/.h` (extern pattern, as `optical_file.c` does) with focal, name, optical file and select code per entry. `lens_cfg.c` becomes table-driven with the same public API; the flash lens_cfg block, the f/6.3 home-clear sentinel and the back-to-wide-open reset are removed; declared aperture range widens to f/1.4–f/32 so the dial reaches every code.

**Tech Stack:** C11 (SAMD21, arm-none-eabi), Python 3 generator, host test suites (`make hosttest`), Windows updater (C# + Python tools).

**Spec:** `docs/superpowers/specs/2026-12-06-focal-coded-lens-select-design.md`

## Global Constraints

- Debug and release builds never share object dirs (`build/obj-debug`, `build/obj-release`); release must link no `diag_*`/`trail_*`/`nvm_log_*` symbol.
- Comments and commit messages: careful English prose, explaining why with reference to measured hardware behaviour.
- Lens selection matches **what the body actually sends** (logged values), not a paper formula — see the anchor rule in Task 1.
- Commit style follows the repo: short imperative prose ("Per-slot optical file (0x3B) built from focal length and exit pupil").
- Host tests compile `src/emount.c` and the servo unmodified; any shim change is in `tools/hosttest/` only.
- Never plan or execute git push; commits only.

## Review Focus

1. **Extrapolated low codes (f/1.4–f/2.2) were never logged from a body.** The formula reproduces all eight anchors above f/2.5, so the low codes should hold, but only hardware can confirm. Test: hardware step — dial each code 1.4–2.2 and confirm EXIF focal (Task 6 final check; host tests pin the table values only).
2. **The dial is now entirely a lens selector.** Setting f/8 "for exposure" silently switches to the 90 mm entry. Expected: documented loudly in README §4.4 with a warning at the top of the lens-table section. Test: none automated; Task 6 docs step pins the wording.
3. **Old `CFG_TYPE_LENS` rows are silently reinterpreted** after upgrade: a field device storing idx 6 (old table = 50 mm) would boot on the new table's idx 6 = 80 mm. Expected: the old row is ignored, not migrated. Test: host test — a cfg row written under the OLD fourcc must be rejected (Task 5).
4. **Boot with no valid row** falls back to the fixed default entry (50 mm). Expected: EXIF focal 50 mm at first boot. Test: host test in Task 5.
5. **With wide-open reset removed, `em_aperture_now` must track 0x1B exactly** — the A7 IV takes the 0x1B reply's pl[0..1] as current; no path may write `EM_APERTURE_MAX` into it after a capture. Test: host test in Task 5.

---

### Task 1: Generator `--table` mode (28 presets with select codes)

**Files:**
- Modify: `tools/gen_optical.py`
- Test: `tools/gen_optical.py --selftest`

**Interfaces:**
- Produces: `gen_optical.py --table --write src/lens_table` emitting
  `src/lens_table.h` (extern declarations) and `src/lens_table.c` (the
  data), following the `optical_file.c` convention — NOT a `static const`
  array in the header, which would duplicate ~10 KB per translation unit.
  Contents: `#define LENS_TABLE_N 28`,
  `struct lens_entry { uint16_t select_av; uint16_t focal_mm; char name[64]; uint8_t optical[296]; }`,
  `extern const struct lens_entry lens_table[LENS_TABLE_N];`
  focal = 14,16,18,20,22,25,28,32,35,40,45,50,56,63,71,80,90,100,110,130,140,160,180,200,220,250,280,320; name `"14 mm"`-style; optical = `build(focal, auto_xpd(focal))` bytes; `select_av` per the code rule below. The generator also deletes a focal/code mismatch loudly (each focal/10 must round to its slot's code — generation fails otherwise, per the spec's anti-goals).

- [ ] **Step 1: Add the code-series function**

**Formula (verified against all logged anchors):**
`av(n) = 4096 + (256 * n) / 3` with integer truncation,
`n = round(6 * log2(F))`, for the third-stop series
1.4 1.6 1.8 2 2.2 2.5 2.8 3.2 3.5 4 4.5 5 5.6 6.3 7.1 8 9 10 11 13 14 16
18 20 22 25 28 32 (n = 3..30). This reproduces every anchor the current
table logs from real bodies: f/2.8=0x1300, f/3.2=0x1355, f/3.5=0x13AA,
f/4=0x1400, f/4.5=0x1455, f/5=0x14AA, f/5.6=0x1500, f/6.3=0x1555 — and
f/2.5=0x12AA falls out of truncation with no special case (the rounding
variant would give 0x12AB, which no body sends). f/1.4=0x1100, f/1.6=0x1155,
f/1.8=0x11AA, f/2.0=0x1200, f/2.2=0x1255, f/32=0x1A00. Implement as one
function `select_av(focal)` with the derivation in a comment citing the
logged anchors.

- [ ] **Step 2: Extend the selftest**

Add assertions to `--selftest`: all eleven values above (the eight anchors,
f/2.5, the five low codes, f/32 — as concrete hex), and that `select_av`
is strictly increasing across all 28 entries.

- [ ] **Step 3: Run the selftest**

Run: `python3 tools/gen_optical.py --selftest`
Expected: PASS, exit 0.

- [ ] **Step 4: Add `--table` output mode (`--write` pair of files)**

- [ ] **Step 5: Verify generation, then commit**

Run: `python3 tools/gen_optical.py --table --write src/lens_table && head -30 src/lens_table.c`
Expected: valid C, 28 entries, first is 14 mm / 0x1100.

```bash
git add tools/gen_optical.py src/lens_table.c src/lens_table.h
git commit -m "gen_optical: --table mode emits the 28 focal-coded lens presets"
```

### Task 2: Aperture range constants widen to f/1.4 – f/32

**Files:**
- Modify: `src/emount.h:377-432` (aperture constant block and its comments)
- Test: `make hosttest` (test_emount asserts on these values; updated in Task 5 — expect red here, green after Task 5)

**Interfaces:**
- Consumes: Task 1's `select_av()` derivation.
- Produces: `EM_APERTURE_MAX 0x10AAu` (f/1.2, `n`=2 in the same derivation
  — reserved as the hardware-version switch, one code below the 14 mm
  entry; *lower* than the old f/1.834 constant 0x11C0, which is the point:
  the 1.2, 1.4 and 1.6 codes sit below the old max), `EM_APERTURE_MIN
  0x1A00u` (f/32), `EM_APERTURE_NOW = EM_APERTURE_MAX`, and
  `#define EM_HW_SWITCH_AV 0x10AAu` — the one constant the toggle path
  (Task 3) and the tests (Task 5) share.

- [ ] **Step 1: Update the three constants and rewrite their comment block**

The comment block at `emount.h:377-432` explains the f/6.3 floor and the
"2.5–5.6 selection window" — replace it with the new rationale: the whole
declared range f/1.4–f/32 is the selection channel; focal ÷ 10, nearest
third stop; cross-reference the design doc. Keep the APEX scale
explanation (`256 × AV + 4096`) intact.

- [ ] **Step 2: Build to see the expected breakage surface**

Run: `make hosttest 2>&1 | tail -20`
Expected: failures in test_emount around the aperture descriptor bytes
(`test_emount.c:577`, `:1011-1012` assert descriptors 0x16/0x33; they
become 0x10/0x58) — this is the Task 5 work list, not a bug.

- [ ] **Step 3: Commit**

```bash
git add src/emount.h
git commit -m "Declare the full f/1.4-f/32 range; both ends are selection codes"
```

### Task 3: lens_cfg.c becomes table-driven (including its emount.c consumers)

**Files:**
- Modify: `src/lens_cfg.c` (full rewrite, ~120 lines), `src/lens_cfg.h` (drop the flash struct, keep the API), `src/emount.c:1200-1210` and `:264` (`lens_home_clear` references — must land in the same task or nothing links), `src/cfg.h` (`CFG_TYPE_LENS` fourcc)
- Test: `make hosttest` (still red on assertions; Task 5 turns it green)

**Interfaces:**
- Consumes: `lens_table[]`, `LENS_TABLE_N` from `src/lens_table.c/.h` (Task 1).
- Produces (signatures unchanged — callers in `main.c` untouched here):
  `void lens_cfg_boot(void)`, `void lens_cfg_request(uint16_t av)`,
  `void lens_cfg_commit(void)`, `void lens_cfg_select(uint8_t idx)`,
  `void lens_cfg_apply(uint8_t idx)`, `uint8_t lens_cfg_hw_version(void)`,
  `extern volatile uint8_t lens_changed;` — and `lens_home_clear` **deleted**.

- [ ] **Step 1: Rewrite lens_cfg.c against the table**

Keep: `EM07_LENS_ID`, `EM3F_NAME(_LEN)` offsets; `lens_cfg_apply`'s logic
(ID = template base + idx, focal × 10, optical pointer, name copy — read
from `lens_table[idx]`, plain `const`, no `volatile` since flash-block
in-place updates are gone). Changes:
  - `lens_cfg_request`: match `av` against `lens_table[i].select_av`
    (exact match, as today); drop the `EM_APERTURE_MIN` sentinel branch
    and `lens_home_clear`.
  - **The f/1.2 hardware-version switch** (`av == EM_HW_SWITCH_AV`, i.e.
    0x10AA): set `lens_hw_toggle = 1` — but only if the previous 0x1B was
    not already the switch code (a static "seen" latch re-armed when any
    other code arrives), so holding the dial at f/1.2 toggles once.
  - `lens_cfg_commit`: if `lens_hw_toggle`, flip the runtime
    `g_hw_version` (1 ↔ 2) and persist it as a new cfg row
    `CFG_TYPE_HW` (`cfg.h` fourcc 'H','W','V','2'; type tag + doubled
    value as CFG_TYPE_LENS; 1 or 2, anything else reads as 2).
  - `lens_cfg_hw_version`: return the runtime value — `lens_cfg_boot`
    reads `CFG_TYPE_HW` (invalid/absent → 2), so the XDETECT shutdown
    path (`main.c`) branches on what the user last chose.
  - `lens_cfg_boot`: saved `CFG_TYPE_LENS` row valid → use it; else
    `LENS_DEFAULT_IDX` — a new `#define` in `lens_cfg.h` naming the 50 mm
    slot (spec's builder call); save it.
  - Delete `lens_cfg` flash object, `first_set()`, the
    `lens_cfg_optical.h` include, the `_Static_assert(sizeof(struct
    lens_cfg)...)`, and `src/lens_cfg_optical.h` itself.

- [ ] **Step 2: Trim lens_cfg.h and rekey the cfg row**

Keep the six function declarations, `lens_changed`, add
`LENS_DEFAULT_IDX` and the toggle latch/`CFG_TYPE_HW` declarations. Delete
the struct, `LENS_CFG_MAGIC`, `LENS_CFG_N`, `LENS_CFG_NAME_LEN`,
`LENS_CFG_OPTICAL_LEN`
— grep `grep -rn "LENS_CFG_\|lens_cfg_optical" src/ tools/` and fix each
consumer here. **Rekey the selection row**: `CFG_TYPE_LENS` fourcc
('L','E','N','S') → ('L','E','N','2') in `src/cfg.h:13` — a field device's
old row (idx 0–7 of the old 8-entry table) must be ignored, not
reinterpreted as an index into the 28-entry table (Review Focus #3); the
comment at `cfg.h` records why the key changed.

- [ ] **Step 3: Cut the emount.c references in the same task**

`src/emount.c:1200-1210`: the `g_m1b_open` block shrinks to

```c
if (g_m1b_open) {
    g_m1b_open = 0;
    if (lens_changed) {
        em_restart_due = 1;
    }
}
```

and `em_ap_reset_due` (definition `emount.c:264`, all reads/writes,
header declaration) is deleted here. Rewrite the block's comment: the
restart reason is now only a lens change; aperture reporting follows the
0x1B exactly (Review Focus #5). Also delete `em_ap_manual()`
(`emount.c:2323-2326`) — its only purpose was the iris-manual report of a
fixed max aperture, now referenced nowhere — and update the
`emount.h:440-443` comment block and `main.c:162-167`'s comment about the
restart reasons.

- [ ] **Step 4: Build the firmware**

Run: `make TOOLCHAIN=/usr/bin/arm-none-eabi- 2>&1 | tail -5`
Expected: builds clean (hosttest still red on assertions).

- [ ] **Step 5: Commit**

```bash
git add src/
git commit -m "Lens selection from a compile-time table; flash block, sentinel and wide-open reset retired"
```

### Task 4: Remove the wide-open reset plumbing in main.c

**Files:**
- Modify: `src/main.c:188-204` and `main.c:2379-2380` (`aperture_reset`), `src/main.c:175-186` (`em_ap_manual` caller)
- Test: `make hosttest` (Task 5 covers the assertions)

**Interfaces:**
- Consumes: Task 3's removal of `em_ap_reset_due` / `lens_home_clear`.
- Produces: after a capture, `em_aperture_now` keeps the last 0x1B value; restart only on `lens_changed`.

- [ ] **Step 1: Delete `aperture_reset()` and its two call sites**

(`main.c:188-204`, `main.c:2379-2380`) and the `em_ap_manual()` call in
`main.c:175-186` (the function itself died in Task 3). Grep
`grep -rn "aperture_reset\|em_ap_reset_due\|em_ap_manual\|lens_home_clear" src/ tools/hosttest/`
to catch any straggler.

- [ ] **Step 2: Build both images**

Run: `make TOOLCHAIN=/usr/bin/arm-none-eabi- 2>&1 | tail -3 && make release TOOLCHAIN=/usr/bin/arm-none-eabi- 2>&1 | tail -3`
Expected: both link; release reports "no diag/trail/nvm_log symbol".

- [ ] **Step 3: Commit**

```bash
git add src/
git commit -m "The dial is the selection channel: no reset to wide open"
```

### Task 5: Host tests — link lens_cfg in, update assertions, add selection coverage

**Files:**
- Modify: `tools/hosttest/shim.c:323-326` (drop duplicate lens_cfg stubs, add `cfg_read`/`cfg_write`/`cfg_clear` stubs over a RAM backing store), `tools/hosttest/test_emount.c:577`, `:1011-1012` (descriptor bytes 0x16/0x33 → 0x10/0x58), `test_emount.c:2150-2166` (`em_ap_manual` test — delete or repurpose), Makefile hosttest link lines (`:178-193` — add `src/lens_cfg.o` to the suites that exercise lens selection)
- Test: `make hosttest`

**Interfaces:**
- Consumes: the final `lens_cfg_*` API and `lens_table.c` (Tasks 1–4).
- Produces: all six suites report `0 failure(s)`.

- [ ] **Step 1: Fix the harness**

`lens_cfg.c` is not currently linked into any suite (the plan's earlier
`:100` reference was the firmware SRCS). Add it to the three suites that
need it, remove the shim's duplicate `lens_cfg_*` stubs
(`shim.c:324-326`), and add RAM-backed `cfg_read/write/clear` stubs so
persistence is testable. On the host there is no restart, so
`lens_cfg_commit` only writes cfg — tests assert selection state after
calling `lens_cfg_boot`/`lens_cfg_request`/`lens_cfg_apply` directly.

- [ ] **Step 2: Update the descriptor assertions**

`test_emount.c:577` and `:1011-1012`: 0x16 → 0x0D, 0x33 → 0x58 (the 0x05
and 0x08 aperture descriptors for the new max/min via `EM_AV_DESC` — the
hosttest red run in Task 2 confirms both numbers).

- [ ] **Step 3: Write the new selection tests (fail first, then pass)**

In `test_emount.c`, add: `lens_cfg_request(0x1300)` + `lens_cfg_apply`
flips `em_focal_mm10` to 2800; `lens_cfg_request(0x12AA)` selects the
25 mm entry; `lens_table` self-consistency (`select_av` strictly
increasing; each focal/10 rounds to its own code); boot with no cfg row
lands on the 50 mm entry (Review Focus #4); a cfg row under the OLD
fourcc is rejected (Review Focus #3); after the `g_m1b_open` path,
`em_aperture_now` equals the last commanded av, not `EM_APERTURE_MAX`
(Review Focus #5); `lens_cfg_request(EM_HW_SWITCH_AV)` + commit flips
`lens_cfg_hw_version()` 2→1 and persists it — a second switch request
without an intervening other code must not toggle again, and a boot after
a saved flip starts at 1.

- [ ] **Step 4: Run the suites**

Run: `make hosttest 2>&1 | tail -10`
Expected: all six suites report `0 failure(s)`.

- [ ] **Step 5: Commit**

```bash
git add tools/hosttest/ Makefile
git commit -m "Host tests: dial selects by focal code; no wide-open reset"
```

### Task 6: Updater cleanup, README, release verification

**Files:**
- Modify: delete `tools/win_updater/src/LensConfig.cs`, `tools/win_updater/src/OpticalFile.cs` (verify no other callers first), `tools/win_updater/cfgblock.py`; strip `CfgAnchor`/lens paths from `tools/win_updater/src/Firmware.cs`, `MainForm.cs` (~25 references), `HelpPage.cs` (+ `assets/hw_version.jpg`), `tools/win_updater/build.sh` (it runs the cfgblock check), updater `README.md` / `spec.md`; `gen_optical.py --defaults` mode and its `write_defaults` (now dead); `README.md` §2.1, §4.4, `:404-409` (0x11C0 constants and the removed `EM_SLOT_B_TYPE1` reference)
- Test: `make release TOOLCHAIN=/usr/bin/arm-none-eabi-` + `tools/verify_image.py`

**Interfaces:**
- Consumes: final firmware from Tasks 2–5.
- Produces: a release image that carries the 28-entry table; updater that only flashes.

- [ ] **Step 1: Delete the updater lens path**

Per the file list above; `grep -rn "CfgAnchor\|LensConfig\|cfgblock\|OpticalFile\|hw_version" tools/win_updater/`
until clean (the csproj uses wildcards, no project-file edits needed).

- [ ] **Step 2: README**

§2.1: the aperture-dial input channel is now implemented — update the ❌
row. New §4.4 subsection, opened with the warning (Review Focus #2): the
whole dial is a selector; set focal ÷ 10, nearest third stop; table of
the 28 codes; how to customize (edit generator args / `lens_table.c`,
rebuild); **switching hardware version on the camera** — dial f/1.2, take
one shot, leave f/1.2 (the restart re-attaches the lens); defaults to v2;
upgrade note: previously saved lens selection is forgotten once;
home
recalibration only via updater cfg clear; wide-open auto-reset gone.

- [ ] **Step 3: Build release and verify — single image**

No v1/v2 targets: the hardware version is a runtime setting (Task 3), so
`make release` alone produces the shipped image.

Run: `make release TOOLCHAIN=/usr/bin/arm-none-eabi- 2>&1 | tail -4 && python3 tools/verify_image.py build/ea9-rebuild-release.bin | tail -6`
Expected: `RESULT: PASS`, no log symbols, image ≈ 28 KB + 10 KB table.

- [ ] **Step 4: Final commit**

```bash
git add Makefile tools/win_updater/ tools/gen_optical.py README.md docs/superpowers/specs/
git commit -m "Updater flashes only; README documents the focal-coded dial and the f/1.2 hardware switch"
```

- [ ] **Step 5: Hardware check (needs the adapter on USB, human in the loop)**

Flash the debug image, dial the body to f/1.4, f/1.6, f/1.8, f/2.0, f/2.2
in turn; confirm each selects the 14/16/18/20/22 mm entry (EXIF focal).
Also confirm the body still boots and drives AF with a declared min of
f/32. These five low codes are extrapolated (Review Focus #1) — if a body
sends different values, capture `em_aperture_req` via the diag trail and
fix `select_av()`'s low range.
