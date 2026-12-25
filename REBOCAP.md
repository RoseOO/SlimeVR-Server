# Native Rebocap tracker support

This fork of [SlimeVR-Server](https://github.com/SlimeVR/SlimeVR-Server) adds native support for **Rebocap VR trackers** (USB dongle `VID_248A:PID_8002`, WinUSB). No Rebocap app, external bridge or UDP emulation is required.

**Reverse-engineering repo (protocol notes, captures, decrypted firmware, analysis tools):**
<https://github.com/RoseOO/Rebocap-RE>

## Targeted firmware

| Device | Target firmware | Notes |
|---|---|---|
| **Tracker** | **v19** | All live tests (streaming, calibration, power/RF/AHRS controls, LED, taps, node-ID change) were done on tracker fw v19. Older v7-v18 trackers use the same frame family but are not individually verified; anything newer than v19 is untested. |
| **Dongle / receiver** | **v10** | USB `VID_248A:PID_8002` (WinUSB). The native reader targets the dongle v10 USB frames (`0x09` status/chip-ID + XOR-whitened `0x18` IMU stream). Dongle v9 is also understood from captures; other versions are untested. |

**Updating firmware:** SlimeVR does **not** flash or update Rebocap firmware. Dongle and
tracker firmware updates have to be done in the official **Rebocap beta app** (the beta
channel, e.g. `Release_V02_Beta03.4.1`; the stable app may not include the newer
receiver/tracker firmware). After updating, verify the versions: a tracker newer than
v19 or a dongle newer than v10 may change the protocol (including the node-ID
command) and are not supported until re-verified.

## Features

- **Native tracker reader** (`RebocapTrackerManager` / `RebocapDongle` / `RebocapDevice`):
  - all 15 logical node slots (0–14) with default body-part mapping (0 waist, 1–4 legs, 5–6 feet, 7 chest, 8 head, 9–14 arms/hands)
  - un-whitening of the `0x18` live IMU stream with the node's 16-byte chip ID, norm validation, clean quaternion output with the corrected axis convention
  - magnetometer vector (µT) coloured green/yellow/red relative to the average of active Rebocap trackers (like the Rebocap app: green ≤10%, yellow ≤25%, red >25% deviation; also listed on the Home panel), battery percentage and RSSI fed into SlimeVR's normal tracker data / UI
  - **battery voltage** from `0x09/0x19` `body[9..10]` (u16 LE mV, native flag-bit4 normalization lookup ported from the native core) converted to percentage with a LiPo OCV curve; voltage shown in the tracker card. The `0xE9/0xF9` signed 13-bit sample is a **frequency offset**, not battery percent (shown separately), alongside status gyro and counter
  - **status readback**: shared fields parsed on both `0x09/0x19` and `0xE9/0xF9` — merge mode (`body[7]` bits1..3), health flags (`FlashError` bit0, `HardwareCheck` i8 `body[30]`, `RegisterCheck` `body[31]==0x75`), tracker-side RSSI (`body[8]`), receiver-side RSSI (forwarded IMU `body[3]`, EWMA 0.7/0.3), battery voltage, reported RGB; `0xE9/0xF9` adds gyro triple, **uptime** (`body[17..20]`, raw seconds) and signed **11-bit** frequency offset (`body[21..22]`, e.g. `0x07FC` -> −4). `0x4A` alternate offsets expire after a backward uptime jump or 1000 accepted IMU frames, like native. Receiver class-D banks validate the duplicated selector (`body[11]==body[12]`) and expose raw sync-difference slots.
  - **receiver (dongle) diagnostics**: class-D frames (`0x0D/0x1D/0x2D/0x3D/0xED/0xFD`) parsed into receiver firmware, RF vector, record word and the three per-slot banks (API `GET /rebocap/receiver`, summary on the Home panel)
  - `0x08`/`0x98` IMU variants accepted (same low-nibble-8 decode); `0x4A` alternate compact offsets parsed with checksum and preferred over `0x0A` when valid
  - hardware details shown in the Rebocap tracker card: Telink TLSR9218 (B91, RISC-V) MCU (SlimeVR `MCUType.TELINK`), ST LSM6DSR-family IMU (WHO_AM_I `0x6B`), and both supported magnetometer variants (LIS2MDL/IIS2MDC or MMC3680KJ/MMC3630KJ)
  - linear acceleration fed to SlimeVR's tap detection (Rebocap's ±8 g accelerometer uses a per-tracker tap gain/window; other trackers unaffected)
- **Per-tracker RGB LED colour** in the SlimeVR tracker settings page (colour picker + Apply), persisted in `%APPDATA%\dev.slimevr.SlimeVR\rebocap-rgb.txt`.
- **Identify button**: blinks a tracker's LED red/blue at ~4 Hz for 8 s, then restores the saved colour.
- **Chip ID** shown in the Rebocap tracker settings card.
- **Tracker-reported calibration parsing**: the periodic `0x0a` (offsets), `0x1a` (acc matrix), `0x2a` (gyro matrix + RF power) and `0x3a` (mag matrix + `mag_scale`) frames are decoded into offsets, 3×3 pos/neg matrices, `mag_scale`, legacy-AHRS flag and anti-mag wire value. Calibrated magnetometer values are used for the displayed µT; the tracker's stored calibration is shown in the Rebocap diagnostics panel and lets anti-magnetic strength work without first running a SlimeVR-side mag calibration. The format is documented in the RE repo's `docs/decomp_calib_frames.md`.
- **RF communication channel**: Home panel buttons to switch between the two Rebocap channels — **Default channel** `[0, 40, 80, 0]` (`00 28 50 00`) and **Channel 1** `[27, 30, 76, 27]` (`1b 1e 4c 1b`). Uses the app's exact `0x13` `MsgSyncFreqNodeId` frames (`body[3]=0xFF` broadcast to all trackers first, then `body[3]=0xC8` dongle-local; checksum at `body[15]`, `body[16]=0x60`). Current channel is read back from the receiver's class-D RF vector (`GET /rebocap/channel`, shown next to the receiver diagnostics). Verified live on the dongle readback (channel 1 ↔ default); trackers switch via the same broadcast frame the app sends.
- **Orientation reset**: per-tracker and all-tracker “Reset orientation” re-seeds the tracker's full orientation (level + heading) from its current accelerometer and magnetometer readings using `MsgSyncOrientation` (`0x07`, `body[11]=0x24`; `0x24` and `0x25` are identical on fw v19). Sends `acc_norm=1.0` and positive `mag_norm=1/|calibrated mag|` (fallback `2.0`); never zero/negative. RAM-only (not persisted), does not change calibration/AHRS mode, and does not halt/restart the tracker (it cancels a pending power action). See the RE repo's `docs/decomp_orientation_reset.md`.
- **Calibration** in tracker settings:
  - gyro zero-bias calibration (hold tracker still): remaps raw gyro to `(y, x, -z)` and sends the mean of samples whose norm lies in the 20th–80th percentile (the Rebocap app's `get_stable_avg`), matching `calibrate_gyro_async`. The app only sends `GYRO_OFFSET`; acc/gyro transformation matrices are factory data and are left untouched (see RE repo `docs/decomp_gyro_calib_algo.md`).
  - magnetometer ellipsoid calibration (hard/soft iron; rotate tracker); functionally equivalent to the app's ellipsoid fit up to parameterisation
  - AHRS mode / anti-magnetic strength controls (also available in the per-tracker “RF, AHRS & anti-magnetic” section)
- **Home-screen "Rebocap calibration (all trackers)" panel**: runs gyro or magnetometer calibration on all connected Rebocap trackers at once.
- **Power/wake reality (fw v19)**: `0x07` shutdown (`body[11]=0x00`) halts the tracker and needs a physical power-on; `0x07` restart (`body[11]=0x23`) has been verified to reboot trackers successfully. The `0x27` heartbeat targets the dongle (`0xC8`) and renews its 180 s host-presence lease; `0x20` `activate_node` is a unicast tracker handshake with a 22-byte device-bound credential payload (not implemented — zero payloads do not authenticate). SlimeVR sends the heartbeat every 15 s, supports an immediate `wake` heartbeat, and no longer blind-sends `0x20` to silent nodes. See the RE repo's `docs/decomp_activate_token.md`.
- **Tap gestures**: SlimeVR's accelerometer-based tap resets work with Rebocap trackers (defaults: 2 taps on chest = yaw reset, 3 taps on left upper leg = full reset, 3 taps on right upper leg = mounting reset; see SlimeVR tap settings). `TapDetection` also logs detected taps to the server log.
- **Original chip IDs / default IDs remembered**: the first node ID at which each tracker chip ID is seen is stored persistently per chip in `%APPDATA%\dev.slimevr.SlimeVR\rebocap-ids.txt` (`<chipHex>=<defaultId>`) and exposed as `defaultId` in `/rebocap/status` (shown as “Default / original node ID” in the tracker diagnostics). Node-ID changes never overwrite the remembered default.
- **Restore default IDs**: per-tracker “Restore default ID (N)” button + Home-panel “Restore default IDs” button (`POST /rebocap/restoreids?node=N|-1`) move online trackers back to their remembered defaults sequentially, using free temporary IDs to resolve swaps/cycles and a short settle delay between moves. Offline/blocking trackers are reported instead of risking collisions.
- **Node-ID change**: UI + API to change a tracker's node ID over RF using the working `0x23` normal-variant command (CRC-16/CCITT-FALSE at `body[30..31]` over `body[0], body[2..5], body[10..29]`, additive checksum at `body[15]`, `body[14]=new_id`). Verified live on firmware v19: node 7 → 8 → 7, with the tracker appearing under the new ID and the change persisted in tracker flash (also updates the RF TDMA slot). The old `0xAE` signed variant is a different, authenticated path and is not needed.

## Local control API (127.0.0.1:21111)

| endpoint | purpose |
|---|---|
| `GET /rebocap/rgb` | current RGB colours per node |
| `POST /rebocap/rgb?node=N&r=R&g=G&b=B` | set a node's LED colour |
| `GET /rebocap/status` | per-node mag (µT) + quality level (`magLevel` green/yellow/red, `magAverageUT`), tracker-reported calibration (offsets, matrices, `magScale`), battery % (`batteryVoltageV`, `batteryRawMv`), `mergeStatus`, `uptimeSec`, 11-bit `freqOffset`, `flashError`/`hardwareCheck`/`registerCheck`, tracker `rssiDbm` + `receiverRssiDbm`, `statusGyro`/`statusFlags`, firmware, chip ID, linear accel, connection |
| `GET /rebocap/receiver` | dongle receiver diagnostics from class-D frames: firmware, RF vector, record word, per-bank validity + slot bytes |
| `GET /rebocap/channel` / `POST /rebocap/channel?value=0\|1` | current RF channel readback and channel switch (`0` = default `[0,40,80,0]`, `1` = channel 1 `[27,30,76,27]`); sends tracker broadcast then dongle-local `0x13` frames |
| `POST /rebocap/identify?node=N&seconds=8` | blink red/blue |
| `POST /rebocap/calibrate?type=gyro|mag&node=N|−1&seconds=S` | start calibration (node −1 = all trackers) |
| `GET /rebocap/calibration` | active calibration task + last results |
| `POST /rebocap/ahrs?node=N&mode=0..4` / `&legacy=0|1` | AHRS merge mode / legacy selector |
| `POST /rebocap/antimag?node=N&value=1..40` | anti-magnetic strength (uses SlimeVR-side mag calibration if present, otherwise the tracker's own reported `magOffset`/`magScale`) |
| `POST /rebocap/orientation?node=N\|-1` | reset orientation (`0x07`, `body[11]=0x24`, `acc_norm=1.0`, positive `mag_norm`); re-seeds full orientation from current acc+mag; RAM-only |
| `GET /rebocap/nodeid` / `POST /rebocap/nodeid?node=OLD&new=NEW` | change a tracker's node ID over RF (`0x23` normal variant + CRC-16; verified live; picks new TDMA slot and persists to flash); GET also reports `restoring`/`remaining`/`restoreMessage` |
| `POST /rebocap/restoreids?node=N\|-1` | restore remembered default node IDs (per tracker or all online trackers; swaps resolved via temporary IDs; `GET` returns restore status) |
| `POST /rebocap/power?node=N\|-1&action=off\|restart\|wake` | power controls: `off` = full shutdown (usually needs a physical power-on); `restart` = reboot (practically verified to reboot trackers on fw v19); `wake` sends an immediate `0x27` host-presence heartbeat to the dongle (target `0xC8`, 180 s lease) — it does not cross RF. `activate` returns HTTP 409: `0x20` requires a device-bound 22-byte credential that is not available. |
| `POST /rebocap/rfpower?node=N\|−1&value=0..18` | RF transmit power (wire = 28 − value; default 10) |
| `POST /rebocap/dump?seconds=15` | dump raw dongle frames to `%TEMP%\rebocap_dump.txt` |

## Notes

- Rebocap does not expose a true RTT/latency field. SlimeVR's Home-screen ping (`Tracker.ping`, shown as `X ms`) is populated with a **rolling average of the interval between accepted IMU frames** (last 60 frames, gaps >250 ms reset it). It is a frame-interval estimate and is also exposed as `frameIntervalMs` in `/rebocap/status` and shown in tracker diagnostics; it is not a round-trip latency.
- Firmware decoding details and all captured protocol frames are documented in the reverse-engineering repo: <https://github.com/RoseOO/Rebocap-RE>
- Building is unchanged from upstream SlimeVR Server (`gradlew :server:desktop:shadowJar`); the GUI is built from `gui/` with pnpm.
