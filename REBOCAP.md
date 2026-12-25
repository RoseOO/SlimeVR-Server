# Native Rebocap tracker support

This fork of [SlimeVR-Server](https://github.com/SlimeVR/SlimeVR-Server) adds native support for **Rebocap VR trackers** (USB dongle `VID_248A:PID_8002`, WinUSB). No Rebocap app, external bridge or UDP emulation is required.

**Reverse-engineering repo (protocol notes, captures, decrypted firmware, analysis tools):**
<https://github.com/RoseOO/Rebocap-RE>

## Features

- **Native tracker reader** (`RebocapTrackerManager` / `RebocapDongle` / `RebocapDevice`):
  - all 15 logical node slots (0–14) with default body-part mapping (0 waist, 1–4 legs, 5–6 feet, 7 chest, 8 head, 9–14 arms/hands)
  - un-whitening of the `0x18` live IMU stream with the node's 16-byte chip ID, norm validation, clean quaternion output with the corrected axis convention
  - magnetometer vector (µT), battery percentage and RSSI fed into SlimeVR's normal tracker data / UI
  - linear acceleration fed to SlimeVR's tap detection (Rebocap's ±8 g accelerometer uses a per-tracker tap gain/window; other trackers unaffected)
- **Per-tracker RGB LED colour** in the SlimeVR tracker settings page (colour picker + Apply), persisted in `%APPDATA%\dev.slimevr.SlimeVR\rebocap-rgb.txt`.
- **Identify button**: blinks a tracker's LED red/blue at ~4 Hz for 8 s, then restores the saved colour.
- **Chip ID** shown in the Rebocap tracker settings card.
- **Calibration** in tracker settings:
  - gyro zero-bias calibration (hold tracker still)
  - magnetometer ellipsoid calibration (hard/soft iron; rotate tracker)
  - AHRS mode / anti-magnetic strength HTTP endpoints (see below)
- **Home-screen "Rebocap calibration (all trackers)" panel**: runs gyro or magnetometer calibration on all connected Rebocap trackers at once.
- **Tap gestures**: SlimeVR's accelerometer-based tap resets work with Rebocap trackers (defaults: 2 taps on chest = yaw reset, 3 taps on left upper leg = full reset, 3 taps on right upper leg = mounting reset; see SlimeVR tap settings). `TapDetection` also logs detected taps to the server log.
- **Node-ID change** (advanced/experimental): UI + API to change a tracker's node ID over RF using the authenticated `0x23` command (`body[3]=old_id`, `body[16..31]=chip_id`, sweeping `body[9]` for the CHECK-2 byte). **Not yet confirmed on hardware**: a full sweep (both direct and with an earlier dongle prep step) did not change node 7 in testing; the verify callee is outside the decrypted firmware, so the signature may not be plain chip-ID equality. See the RE repo's `decomp_nodeid_auth_debug.md`.

## Local control API (127.0.0.1:21111)

| endpoint | purpose |
|---|---|
| `GET /rebocap/rgb` | current RGB colours per node |
| `POST /rebocap/rgb?node=N&r=R&g=G&b=B` | set a node's LED colour |
| `GET /rebocap/status` | per-node mag (µT), battery %, RSSI, firmware, chip ID, linear accel, connection |
| `POST /rebocap/identify?node=N&seconds=8` | blink red/blue |
| `POST /rebocap/calibrate?type=gyro|mag&node=N|−1&seconds=S` | start calibration (node −1 = all trackers) |
| `GET /rebocap/calibration` | active calibration task + last results |
| `POST /rebocap/ahrs?node=N&mode=0..4` / `&legacy=0|1` | AHRS merge mode / legacy selector |
| `POST /rebocap/antimag?node=N&value=1..40` | anti-magnetic strength (after a SlimeVR-side mag calibration) |
| `GET /rebocap/nodeid` / `POST /rebocap/nodeid?node=OLD&new=NEW` | experimental node-ID change status/start (sends signed `0x23` frames directly to the tracker; no dongle host-node change) |
| `POST /rebocap/power?node=N\|−1&action=off\|restart\|wake\|activate` | tracker power controls (`off` = full shutdown, needs physical button to turn on; `wake` = heartbeat + `0x20` activate) |
| `POST /rebocap/rfpower?node=N\|−1&value=0..18` | RF transmit power (wire = 28 − value; default 10) |
| `POST /rebocap/dump?seconds=15` | dump raw dongle frames to `%TEMP%\rebocap_dump.txt` |

## Notes

- Rebocap does not expose a latency/timestamp field, so SlimeVR's ping indicator is left unset for these trackers.
- Firmware decoding details and all captured protocol frames are documented in the reverse-engineering repo: <https://github.com/RoseOO/Rebocap-RE>
- Building is unchanged from upstream SlimeVR Server (`gradlew :server:desktop:shadowJar`); the GUI is built from `gui/` with pnpm.
