# AVATTO push‑2‑dim firmware — build, flash & Z2M

Custom firmware (based on `romasku/tuya-zigbee-switch`) that moves your
push2dim logic onto the AVATTO relay modules and exposes each gang as a normal
**dimmable Zigbee light** (On/Off + Level Control). No more Node‑RED brightness
tracking — the module generates the relay pulses/holds itself and reports
on/off + brightness back over Zigbee.

Three devices are included: **1‑gang (TS0001), 2‑gang (TS0002), 4‑gang (TS0004)**.

---

## 1. Apply the changes

If you're working from a fresh clone of the repo, apply the patch:

```bash
git checkout -b push2dim
git apply push2dim_firmware.patch
```

The patch adds one new module (`src/zigbee/p2d_cluster.{c,h}`), wires it into
the config parser / command dispatch / Makefile, and adds three
`device_db.yaml` entries. `p2d_cluster.c` / `.h` are also included separately
for reference.

## 2. One‑time toolchain setup

```bash
make_scripts/make_install.sh      # installs deps + Telink SDK/toolchain
source .venv/bin/activate
```

(Or open the repo in VS Code and "Reopen in Container" — the dev container does
this for you.)

## 3. Build

Build the router firmware for whichever module you want:

```bash
# 1-gang
BOARD=MODULE_AVATTO_P2D_TS0001 DEVICE_TYPE=router make board/build-firmware
# 2-gang
BOARD=MODULE_AVATTO_P2D_TS0002 DEVICE_TYPE=router make board/build-firmware
# 4-gang
BOARD=MODULE_AVATTO_P2D_TS0004 DEVICE_TYPE=router make board/build-firmware
```

The binary lands in:

```
bin/router/MODULE_AVATTO_P2D_TS000X/tlc_switch-<version>-<hash>.bin
```

Add `DEBUG=1` to get UART prints on the TX pin while you test.

## 4. Flash

Same wire procedure you've used before (`docs/flashing/telink.md`): 3.3 V, GND,
SWS→TX, RESET→RTS, then pvvx web flasher → Erase All Flash → Write to Flash.

Because the module is already running custom firmware you can also do this over
the air later, but for the **first** push2dim flash wire is the clean path (the
pinout/model changes).

## 3b. Building on GitHub (Actions) instead

This works exactly like the previous version — the patch is CI‑safe:

1. Fork, apply the patch on a branch, push.
2. On your fork: **Actions → Build Firmware → Run workflow** on that branch.
3. It builds all boards (including the three `MODULE_AVATTO_P2D_*`), regenerates
   the Z2M converters / ZHA quirks / supported‑devices list, and commits the
   results. Grab the `.bin` from `bin/router/MODULE_AVATTO_P2D_TS000X/`.

The generators were taught the new push2dim `P` token, so the online build now
**auto‑produces the Z2M converter** for these devices inside the repo's
`zigbee2mqtt/converters/switch_custom.js` (and the v1 file). If you build online
you can use that generated converter directly and ignore the standalone
`avatto_push2dim.js` below — they're equivalent. The standalone file is only for
when you *don't* rebuild the repo.

## 5. Zigbee2MQTT converter

Add `avatto_push2dim.js` under **Settings → External converters**, restart Z2M,
then **re‑interview** each device (the model id changes to `TS000X-P2D`, so Z2M
needs to re‑resolve it). Each gang shows up as a dimmable light plus a set of
config entities for the timing values.

---

## Config strings (what got flashed)

The pin mapping mirrors the stock AVATTO relay↔switch pairs; the `P` token is
"push2dim light": `P<relay_pin><button_pin><pull>`.

| Device | config string |
|---|---|
| TS0001 | `4rbqgcuv;TS0001-P2D;BC2u;LD2i;PC0D3u;` |
| TS0002 | `mtnpt6ws;TS0002-P2D;BC2u;LD2i;PC0D3u;PD4D7u;` |
| TS0004 | `5ajpkyq6;TS0004-P2D;BC2u;LD2i;PC0D3u;PD4D7u;PC1B6u;PC4A0u;` |

Every gang is configured with a local wall‑button input on its `S` pad
(`D3/D7/B6/A0`). On the module where a physical wall switch is wired, that gang
follows the button directly: **relay closed while held, open on release**, and
the firmware reads the hold to update state. Gangs with nothing wired to `S`
simply never see a local press and are controlled purely over Zigbee — harmless.
If you'd rather not have the unused inputs at all, drop the button pins (e.g.
`PC0` instead of `PC0D3u`).

## Behaviour

Ported straight from your Node‑RED model, defaults **75 / 1000 / 3000 / 100 ms**
(pulse / time‑before‑dim / full‑sweep / direction‑flip):

- **On/Off** → one 75 ms toggle pulse. Redundant commands are suppressed so the
  driver never gets toggled the wrong way.
- **Set brightness (absolute)** → holds the relay for `time_before_dim + ramp`.
  If the required direction is opposite to the next natural one, it inserts a
  short flip‑hold first (and compensates the main ramp for it).
- **From off → a brightness** → single hold that turns the driver on and ramps
  up from `min_level`.
- **Level Control Options** → ExecuteIfOff is enabled while the relay is active
  so a plain Stop can release a hold that started while the tracked state was off.
- **Local wall button** → short press toggles, longer hold dims; direction
  alternates each hold, exactly like the driver.
- State + brightness + all timings persist to NV across power loss. On boot the
  firmware restores its tracked state and does **not** pulse the relay (the
  push2dim driver keeps its own state), so the two stay in sync.

Every timing is a Zigbee attribute (`0xff10‑0xff15` on the On/Off cluster),
surfaced in Z2M, so you can tune per light without reflashing. `next_dim_direction`
is exposed too, as a manual re‑sync escape hatch.

## Known limitation (inherent to push2dim)

There's no feedback from the LED driver, so brightness is tracked open‑loop.
After a **direction change** the real level can drift by roughly one
`flip_pulse` worth of steps (~8 at defaults) versus the reported value. It
self‑corrects at the ends of travel (a hold that hits min/max re‑anchors), and
you can trim `flip_pulse_ms` / `max_dim_time_ms` to match your driver. This is
the same trade‑off your Node‑RED flow already lived with.

## ⚠️ Tested in simulation, not yet on hardware

The state machine (pulse/ramp sequences, dimming math, direction flips, local
button gestures) was validated with a simulation harness — all scenarios pass.
It has **not** been run on a real module here, and I couldn't build the Telink
`tc32` binary in this environment. So on first flash:

1. Verify **on/off** works and doesn't double‑toggle.
2. Then test **set‑to‑50%**, **set‑to‑100%**, **set‑to‑min**.
3. Then the **wall button** short‑press and hold.
4. Tune `max_dim_time_ms` first if the ramp over/undershoots (measure a real
   full sweep of your driver and set it to that).

Keep the UART handy (`DEBUG=1`) for the first device — the prints show each
command and relay action.
