# EA9 Windows Firmware Updater — Requirements

A small Windows GUI program: the user plugs in USB, clicks one button, and the firmware is written to the LM-EA9.

## 1. Technology

- **C# + WinForms, targeting .NET Framework 4.8.** Windows 10/11 ship with it, so the user installs nothing.
- The output is a **single exe**: no extra DLLs, no installer.
- **Must build on Ubuntu:**
  - Use `dotnet build` (.NET SDK).
  - SDK-style `.csproj` with `<TargetFramework>net48</TargetFramework>`, referencing the NuGet package `Microsoft.NETFramework.ReferenceAssemblies`.
  - Do not depend on the Visual Studio designer; lay out the UI in code.
- **USB HID via P/Invoke** to the Windows system DLLs `hid.dll`, `setupapi.dll` and `kernel32.dll`. No third-party libraries.
- Running and testing happen on Windows.

## 2. Function: write EA9 firmware over USB

- The protocol is exactly the one in `tools/ea9flash.py`, which is the reference:
  - Device VID:PID = `0483:575A`, 64-byte HID reports.
  - Sequence: CHECK → START (with a version triplet) → send 64-byte chunks, one per ACK → pad with zeros up to `(len // 1024) * 1024 + 1024`.
- Windows I/O details:
  - Write: 65 bytes = report ID `0x00` + 64 bytes.
  - Read: 65 bytes arrive; the first byte is the report ID and must be stripped.
- If no device is found, tell the user that the adapter must be plugged into the PC's USB and **must not be mounted on the camera**.
- Writing must not freeze the UI and must show progress. Disable the button while writing, so it cannot be clicked twice.

## 3. Firmware bundled in the exe

- The `.bin` firmware is built from source by `build.sh` (release configuration) and compiled into the exe as an embedded resource (EmbeddedResource). The generated `firmware/` directory is not committed.
- The user does not need to, and cannot, choose an external .bin file.
- The version declared in START is also stored in the project, next to the firmware. The user does not enter it.
- The embedded image is the release build (section 5.4).

## 4. UI

**Language.** English and Chinese, from `src/Strings.cs`. At start the window is Chinese if the Windows display language is Chinese (`zh`, simplified or traditional), English otherwise; the choice is not remembered. A drop-down at the top right (English / 中文) switches at once and keeps what the user typed. The change log follows it (`changelog.txt` / `changelog.zh.txt`). Errors from the HID and firmware layers stay in English. Lens names stay ASCII (5.3), so the Chinese hint reads "镜头名称只允许输入英文字母、数字和符号".

Top to bottom:

1. **Release notes**: multi-line, read-only text box showing the change log.
   - The change log is a separate file in the repo, e.g. `changelog.txt`, also embedded in the exe at build time.
   - **What is the difference**: version 1 has less room past infinity, so to focus at infinity it must retract to its end stop; version 2 need not, which is easier on the mechanism;
   - **How to choose**: version 2, unless the adapter is version 1 hardware and cannot focus at infinity.
3. **Lens table**: one row per slot. Enter each lens in the row of the aperture chosen for it; to change lenses, set that aperture and press the shutter, and the adapter restarts with that lens; then set the aperture back to its widest.

     | Column | Content |
     |---|---|
     | Aperture | `f2.5`, `f2.8`, `f3.2`, `f3.5`, `f4.0`, `f4.5`, `f5.0`, `f5.6`, read-only: the aperture that selects the slot on the camera (row 1 is entry index 0); errors and the confirmation name a row by it |
     | Focal Length (mm) | input, empty by default, digits only |
     | Lens Name | input, empty by default; hidden while the slot's focal length is empty or 0 |
     | Exit Pupil (mm) | drop-down, 20 to 80 in 2.5 mm steps (`20 22.5 25 … 77.5 80`); hidden while the slot's focal length is empty or 0 |

   A last row, `f6.3`, has no inputs, only the text **Reset motor homing**: a shot at f6.3 clears the adapter's stored homing, and it restarts and finds the infinity stop again.

   Below the table, on its own line and right-aligned, two links:
   - "How to switch lenses?" opens a help page: switching by aperture, as above, and what f6.3 does;
   - "How to choose the exit pupil?" opens a help page (what the exit pupil is for; keep the preselected value unless the lens's is known; try the neighbours if off-centre focus is consistently off).


   Input rules are in section 5.3.
4. **Adapter**: connection state and bootloader version (see "Adapter detection" below).
5. **Write button**: checks the configuration (section 5.3), shows it in a confirmation dialog, then writes the firmware.
   - Enabled only while an adapter that answered CHECK is connected.
   - A progress bar shows write progress.
6. **When writing finishes**: a dialog tells the user to **unplug the USB**.
   - If writing fails, a dialog says why.
   - After a successful write the button stays disabled until the adapter is unplugged and plugged in again.

### Adapter detection

Every 2 seconds the updater looks for the adapter on USB. A poll only enumerates USB devices and does not talk to the adapter. When an adapter appears, the updater sends CHECK (read-only) **once** to read its version. This runs in the background and does not freeze the UI. Polling pauses while writing.

| State | Adapter row | Status line | Write button |
|---|---|---|---|
| Not found | `Not connected` | `Please connect the adapter to this computer by USB.` | disabled |
| Found, answered CHECK | `Connected, bootloader version x.y.z` | ready | enabled |
| Found, no valid answer | `Not responding` | asks the user to unplug and plug it in again | disabled |
| Written successfully | `Firmware written` | `Done. Unplug the USB cable.` | disabled until the adapter is unplugged and plugged in again |

If writing fails, the next poll checks the adapter again.

The bootloader version is the triplet the bootloader recorded at the last START, i.e. what the last updater declared. It is **not** the firmware version the camera shows (message 0x07). This updater declares `Firmware.DeclaredVersion` (2.5.0) in START. There is no UI to change it.

## 5. The firmware image

The firmware carries its own lens presets (28, one per selectable dial stop f/1.4-f/32, generated into `src/lens_table.c` by `tools/gen_optical.py --table`) and its hardware version, a runtime setting switched on the camera by dialing f/1.2 and taking a picture (see `docs/superpowers/specs/2026-12-06-focal-coded-lens-select-design.md`). There is no configuration block: the updater flashes the release image exactly as `make release` built it. Nothing in the image is patched, and no addresses are looked up at build time.

## 6. Building

```
tools/win_updater/build.sh        # -> tools/win_updater/out/Community EA9 Firmware Updater v<ver>.exe
```

2. `dotnet build -c Release` compiles the exe with `firmware/ea9.bin` and `changelog.txt` embedded. The build fails if the image is missing.

Needs the ARM toolchain and ASF4 (README section 4) and the .NET SDK (8.x; `DOTNET=` overrides the path). The output is one file, `Community EA9 Firmware Updater v<ver>.exe` (`<ver>` = `Firmware.DeclaredVersion`); there is no `.exe.config`.

Source layout:

| File | Content |
|---|---|
| `src/Hid.cs` | Windows HID via P/Invoke; overlapped I/O with timeouts |
| `src/Flasher.cs` | the bootloader protocol, mirroring `tools/ea9flash.py` |
| `src/Firmware.cs` | embedded resources, finding and checking the configuration block, the patch |
| `src/MainForm.cs` | the window, laid out in code |
| `src/Strings.cs` | every text in the window, English and Chinese; UTF-8 with BOM |
| `changelog.txt`, `changelog.zh.txt` | the release notes shown in the window, English and Chinese |

## 7. Open questions

None at the moment.
