# Unitree Fleet

[中文](README.md) · **English**

A PyQt6 desktop app for **controlling multiple Unitree robots simultaneously** (Go2 quadrupeds, G1 humanoids) via WebRTC data-channel. Supports LAN group control, timed choreographies, and live recording.

> 🐕🤖 One laptop, one UI, N robots.

![PyQt6](https://img.shields.io/badge/PyQt6-6.4+-blue) ![Python](https://img.shields.io/badge/Python-3.10+-green) ![Platform](https://img.shields.io/badge/Platform-Windows%20%7C%20macOS-lightgrey) ![License](https://img.shields.io/badge/License-MIT-blue)

---

## ✨ Highlights

- **Multi-robot concurrency**: Mix any number of Go2 and G1 robots; commands dispatched concurrently via `asyncio.gather`.
- **Battery levels** appear in both the robot list and the MCP control view. Levels from 11% to 20% are amber and levels up to 10% are red. A dash means the robot is disconnected or has yet to report a reading.
- **New-firmware support**: Handles the `data2=3` encrypted handshake (Go2 ≥ 1.1.15 / G1 ≥ 1.5.1). Built-in Unitree cloud login to fetch the per-device AES-128 key in one click.
- **Three ways to add a robot**:
  - `+ Add by IP` — enter IP / SN / AES key (works for both Go2 and G1)
  - `📡 Scan LAN` — UDP multicast auto-discovery (**Go2 only**; use IP-Add for G1)
  - `📂 Load Preset` — restore a saved list of robots with one click
- **Preset save/load**: Snapshot the current robot list as a named preset for different show configurations.
- **Choreography**:
  - Multi-track timeline editor mapped to robots by list position
  - Go2 sport actions (dances, stunts) and G1 arm/mode actions have fixed durations to prevent drift
  - Append multiple choreographies in parallel
- **Live recording**: Capture live user operations (actions, movement, mode switches) and export as replayable `ChoreoScript`.
- **Keyboard + touch**: `WASD` / arrows for forward/back/turn, `Z/X` for strafe, `Space` for e-stop; all buttons are touch-friendly.
- **Bilingual (中文 / English)**: Toggle via the `🌐 中` button in the top-left header; preference persists to config.

---

## 📦 Installation

### 1. Install dependencies

```bash
git clone https://github.com/Owen1257173018/unitree-fleet.git
cd unitree-fleet

# Install the local WebRTC library (includes local patches: EC pubkey support + zh-CN Windows header fix)
pip install -e unitree_webrtc_connect-master/

# Install app dependencies
pip install -r requirements.txt
```

### 2. Run

```bash
python MultiRobotApp.py
```

### 3. (Optional) Bundle as a standalone app

The `MultiRobotApp.spec` supports both Windows and macOS — **you get whichever platform you build on**:

```bash
pip install pyinstaller
pyinstaller MultiRobotApp.spec
```

- Windows → `dist/MultiRobotApp.exe` (onefile, double-click to run)
- macOS → `dist/MultiRobotApp.app` (drop it into Applications)

> Cross-compilation is not supported; run PyInstaller on the target OS.

---

## 🚀 Quick Start

### Connecting old-firmware robots (Go2 < 1.1.15 / G1 < 1.5.1)

1. Put the computer and the robot on the same Wi-Fi subnet (or connect to the robot's hotspot directly).
2. **Go2**: click `📡 Scan LAN` → `Start Scan` (leaving the SN box empty scans all online Go2s) → check items → `✅ Add Selected`
3. **G1**: click `+ Add by IP` → fill IP / SN / choose type G1 → connect

### Connecting new-firmware robots (data2=3)

New firmware requires a **per-device AES-128 key** stored in Unitree's cloud. Two ways to get it:

- **A (recommended) — in-app fetch**: In the scan result or the Add-by-IP dialog, click the `☁` button → enter your Unitree account credentials → key is filled in and cached automatically.
- **B — CLI**: `python -m unitree_webrtc_connect._cli --email <your-email> --sn <robot-SN>`

Once fetched, the key is stored in the local config — you don't need to log in again for that robot.

### Save / restore a preset

Save the currently added robots as a named preset: `💾 Save Preset` → name it (e.g. "ShowA").
Next time, `📂 Load Preset` → pick it → all robots connect at once.

Choose **Edit preset** to rename a preset, edit robot connection details, or reorder the devices offline. **Overwrite** updates the original preset without connecting. Selecting an existing name in **Save Preset** replaces its entire device list.

### Local adjustments for two Go2s

For a close, same-side row, the desktop checks both positions for at least 0.4 seconds without moving if the requested heading is within 3° and any requested translation is within 5 cm. A move out to regular spacing must still reach at least 80 cm.

If either robot's avoidance is off or unconfirmed, the desktop asks for one local confirmation before moving to align headings, adjust the layout or move into a column. Check both robots and the path on site and supervise the entire adjustment. Heading and layout corrections in this mode are limited to 6 cm/s and 5°/s. The dialog defaults to cancel and expires after 30 seconds. A new avoidance reading or a loss of feedback invalidates the confirmation. The software leaves avoidance settings unchanged. Confirmation never carries over to another adjustment, automatic dance recovery or MCP.

Local joystick driving with position hold works even when obstacle avoidance is off or unconfirmed. Releasing the controls stops motion and keeps the hold active. Supervise the path on site. Close-range speed limits, spacing checks, pose monitoring and stop controls remain active.

### Moving two Go2s from a close row into a column

In the desktop formation editor, choose the column preset and select **Apply preset**. For a pair less than 80 cm apart, the lateral spacing must exceed the fore/aft offset, the heading difference must be within 15°, and both robots must have enough side clearance. Set the follower's target at least 80 cm directly ahead of or behind the reference, with a relative heading of 0°. Check the entire path and stopping space on site before selecting **Move to column in stages**.

If prompted, confirm the entire route once. The reference stays still. The follower moves out on its own side at up to 0.06 m/s, targeting 90 cm of lateral spacing. Both robots must settle for at least 0.4 seconds with at least 84 cm of lateral spacing before the follower takes the dashed route at up to 0.12 m/s. The controller checks the 80 cm minimum centre spacing on each segment and verifies the final stop before resuming position hold. Both robots need fresh pose feedback throughout. Use **Stop movement** or cancel the hold to interrupt.

### MCP choreography and control

Open **MCP settings** in the bottom right. The server starts only when enabled. It defaults to loopback at `http://127.0.0.1:18765/mcp` with a bearer token. **Allow LAN access** binds one port on all IPv4 interfaces (`0.0.0.0`). Remote clients use the host's actual IP address. HTTP is unencrypted and clients on other subnets can connect if routing and firewall rules permit. If you disable authentication, every client that can reach the endpoint can use the enabled tools.

Copy the URL and token before connecting. Once a client initializes, only **Take over** and **Emergency stop** remain available locally. Taking over stops MCP and its tasks, restores manual control and keeps device connections. Emergency stop (Space) covers all connected robots. G1 damping requires separate confirmation. After an emergency stop, check the robots before taking over.

By default, MCP requires verified avoidance on both Go2s for pair motion. To authorize movement with avoidance off or unknown, enable robot control and select **Allow pair motion with avoidance off or unknown (this session only)** before starting the service. This applies to all authorized clients of this listener and does not change either robot's settings. Check `fleet_status.allow_unverified_avoidance` for the active permission. A restart requires a fresh opt-in.

Use `dance_catalog`, `dance_preview` and `dance_save` without connecting hardware. Saving replaces a compatible file with the same name in `choreo_auto/`. The [two-Go2 example](examples/双机呼应.json) includes the editable program under `mcp_program`. Playback and preset writes require enabling the session control option locally. Check the entire device order with `fleet_status` before `dance_play`. Use `dance_status` or `stop` to monitor or cancel. [All 21 tools and setup examples (Chinese)](docs/MCP.md).

---

## 🏗 Architecture

```
MultiRobotApp.py  →  main_window.py  →  backend.py  →  unitree_webrtc_connect-master/
   (entry)           (PyQt6 UI)         (async logic)     (WebRTC library)
```

- **`backend.py`** owns a dedicated asyncio event-loop thread. All robot connections and commands run there. Results are posted back to the Qt UI thread via `pyqtSignal`.
- **`main_window.py`** has the left robot list + the right control panel; the panel switches between Go2 / G1 / mixed UIs based on the current selection.
- **`choreography.py`** contains the choreography editor, player, and `RecordingSession`.
- **`i18n.py`** is a tiny translation layer: Chinese-as-key with an English dictionary; misses fall back to Chinese.
- **`unitree_webrtc_connect-master/`** is a local fork of the official library with a few patches (EC pubkey fallback, zh-CN Windows header fix, etc.) — see credits below.

---

## 3D mapping

Click `3D Mapping` at the top of the control panel to open a non-modal capture window. Select a connected Go2, click `Start capture`, drive it around the scene with the existing movement controls, then click `Stop capture`. The background thread uses the bundled WebRTC native LiDAR decoder and only accumulates a consistent registered `odom`, `map`, or `world` frame. Unlabelled or local sensor frames are reported and skipped because this app does not have verified LiDAR extrinsics and timestamp synchronization.

Without a robot, click `Load offline demo` to check the Three.js view, orbit/zoom controls, and PCD export. Three.js is bundled locally and the viewer does not access a CDN. PCD import and export currently support ASCII files. LiDAR model support, firmware point-cloud frames, and loop-closure error still require live-device validation.

---

## Offline route preview (virtual robots only)

Open **3D Mapping → Offline route preview** or run `python -m offline_nav_dialog` without connecting any robot. The built-in package is `examples/offline_navigation_demo.json`; pass a saved JSON file as the module argument to reopen it. Pick a goal near **(8.25, 0.25) m** for Go2-A. Mark the follower's destination near **(8.25, 1.75) m** as a no-go cell: the formation route disappears and names Go2-B, while Go2-A alone can still reach its goal.

The simulator localizes each virtual robot from named landmark pairs in its own odometry frame. Routes check swept body clearance with fixed map-frame offsets; they are **not** live commands, rotating formations, or a substitute for on-board obstacle or drop protection.

After choosing a goal, open **Simulate turns and execution…** to test a separate turning formation and start it with explicit confirmation. Inject a virtual member's disconnect, obstacle, missing ground, drop, or localization loss to verify stopping without an automatic restart. No motion command reaches the SDK.

To create a single-level draft from an ASCII PCD, run `python -m offline_nav_import INPUT.pcd draft.json --map-id=ROOM --floor-z=HEIGHT_IN_METRES`. This requires an explicit horizontal-floor height in the input frame and a **new** output path. The draft records the source basename, digest and assumed height, leaves unknown cells blocked, and contains no robot localizations. Retain the original PCD separately.

To bundle the original scan with a versioned grid and replay two separate odometry sessions:

```bash
python -m examples.make_localization_replay ./go2-replay-demo
python -m go2_map_localization pack ./go2-replay-demo/map.json ./go2-replay-demo/map.pcd ./replay.go2map
python -m go2_map_localization localize ./replay.go2map ./go2-replay-demo/observations.json --reference A
```

The main control panel distinguishes the requested Go2 obstacle-avoidance setting from the device's read-back. **Read device status** only queries the current connection. It is not evidence of obstacle-avoidance coverage on a motion channel or of a confirmed physical stop.

---

## 🛠 Config file

On first launch the app creates `unitree_robots_config.json` in the program directory:

```json
{
  "saved_configs": [
    {
      "name": "ShowA",
      "robots": [
        {"name": "DogA", "robot_type": "go2", "ip": "192.168.1.100",
         "aes_128_key": "abc...32-hex...", "sn": "B42D..."}
      ]
    }
  ],
  "unitree_email": "you@example.com",
  "language": "en"
}
```

> **Note**: passwords are never written; only the email is remembered to prefill next time. AES keys are stored in plaintext, so **don't share this config file** with anyone.

---

## ⚠️ Known limitations

- New-firmware robots must first be activated/bound via the official Unitree app (only devices visible in your cloud device list can have their key fetched).
- LAN scan only detects Go2 (relies on Unitree's multicast protocol). Use `+ Add by IP` to add G1 manually.
- LAN scan relies on the router allowing UDP multicast on the same subnet; some corporate/hotel networks block this.
- The 3D capture workflow needs a connected Go2 with a supported LiDAR stream. It is intentionally manual and does not drive the robot automatically.
- In rare cases Qt's `InternalMove` drag-drop wipes custom widgets; `RobotListPanel._on_order_changed()` re-binds them as a fallback.

---

## 🤝 Credits

- Upstream WebRTC library: **[unitree_webrtc_connect](https://github.com/legion1581/unitree_webrtc_connect)** by Konstantin Severov (MIT License). This repo bundles a local fork with the following patches:
  - EC public-key fallback added to `encryption.py`
  - Fix for `time.strftime("%Z")` returning non-ASCII on Chinese Windows in `unitree_cloud.py`
  - Structured exceptions + AES-128 key flow (kept in sync with upstream)
- UI colors: [Catppuccin Mocha](https://github.com/catppuccin/catppuccin).
- Unitree's official robots, documentation, and SDK.

---

## 📄 License

Released under the **MIT License**. The `unitree_webrtc_connect-master/` subdirectory retains its original MIT License, © Konstantin Severov.
