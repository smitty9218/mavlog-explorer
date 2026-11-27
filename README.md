# MAVLink Log Explorer

A standalone desktop app for examining drone flight logs. It's built on **pymavlink 2.4.50**.
Students double-click it, then drag in a log. They don't need to install Python.

**Supported logs:** ArduPilot DataFlash logs (`.bin`, `.log`) and MAVLink telemetry logs (`.tlog`).

## What it shows

| Tab | What students see |
|---|---|
| **Summary** | Evidence details (path, size, **SHA-256**, **MD5**, analysis time).<br>Aircraft identifiers: firmware and git hash, flight-controller board and **board UID**, system IDs, `BRD_SERIAL_NUM`, and lifetime `STAT_*` counters.<br>Flight statistics: start and end time, armed time, distance, max altitude and speed, home, takeoff and landing points, battery. |
| **Map** | The flight path on satellite, street or topo imagery, with home and landing markers. Mode-change pins are optional. A timeline slider and ▶ button replay the flight, showing time, position, altitude, speed and mode as it goes. |
| **Timeline** | Flight modes (with ArduPilot's *reason*, e.g. "Battery failsafe"), arm and disarm, events, errors, autopilot text messages and parameter changes. Each category can be filtered and searched. Double-click a row to jump to that moment on the map. |
| **Parameters** | Every parameter in the log, searchable. Identifying parameters and parameters that changed during the log are highlighted. |
| **Messages** | Every message type with counts, a preview of the first 2,000 rows, and CSV export. |
| **Plot** | One-click plots: altitude, speed, battery, attitude, GPS satellites, vibration and RC input. Any message field can also be plotted, with zoom and pan. Mode changes are marked and armed periods are shaded. |

**Export menu:**

- A forensic report (HTML). It opens in a browser, and students can use Print → Save as PDF.
- The flight path as Google Earth KML (time-stamped, with mode-change placemarks).
- The flight path as GPX or CSV.
- The timeline, parameters or any message type as CSV.
- Every message type as a folder of CSV files.

**Time basis:**

- DataFlash logs use the autopilot's GPS clock, in UTC. If a log has no GPS time, the app says so.
- `.tlog` times come from the ground-station computer's clock.

The report states which time basis applies.

## Getting the app

You build the `.exe` (Windows) and `.app` (Mac) once. After that, students just copy and run them. There are two ways to build.

### Option A: GitHub builds them for you (no local setup)

1. Create a GitHub repo and upload this folder, including the hidden `.github` folder.
2. Open the repo's **Actions** tab. Choose **Build apps**, then **Run workflow**.
3. After about 10 minutes, download the results from **Artifacts**:
   - `MAVLink-Log-Explorer-windows` contains the `.exe`.
   - `MAVLink-Log-Explorer-mac-arm64` is for Apple-silicon Macs.
   - `MAVLink-Log-Explorer-mac-intel` is for Intel Macs.

### Option B: build on your own computer

You need **Python 3.12** from python.org on the *build* computer only.

- **Windows:** double-click `build_windows.bat`. The result is `dist\MAVLink Log Explorer.exe`, a single file to share.
- **Mac:** run `./build_mac.sh` in Terminal. The result is `dist/MAVLink Log Explorer.app` plus a zip to share.
  - A Mac build runs only on the same type of chip it was built on (Apple silicon or Intel).

## First launch on student machines

The apps are not code-signed, so each operating system warns once:

- **Windows SmartScreen:** click **More info**, then **Run anyway**.
- **macOS:** right-click the app and choose **Open**, then **Open** again. On macOS 15 and later you may instead need to go to System Settings → Privacy & Security → **Open Anyway**.
  - Alternatively, run this in Terminal: `xattr -dr com.apple.quarantine "/Applications/MAVLink Log Explorer.app"`

## Sample logs (`samples/`)

| File | What it is |
|---|---|
| `copter_flight.tlog` | Real ArduCopter SITL telemetry log, ~40 minutes, with many mode changes and arm/disarm cycles. It comes from pymavlink's test data. |
| `plane_short.BIN` | Short real ArduPlane DataFlash log from pymavlink's tests. It has 800+ parameters, the board UID and lifetime STAT counters. |
| `copter_synthetic_DEMO.bin` | **Synthetic** DataFlash log built from the tlog's track, for demonstrating DataFlash features (EV/ERR/MODE reasons, battery). Its identifiers are made up. |

## Good to know

- **Read-only:** logs are only read and never modified. Hashes are computed before parsing.
- **Map imagery needs internet** (Esri tiles). Offline, the flight path still draws on a blank background, and every export still works.
- **Large logs** (hundreds of MB) take a little while to load. Progress is shown at the bottom.
- **Licensing:** pymavlink is LGPL-3.0 (ArduPilot project). Map imagery is © Esri and its data providers.

## Developer notes

- Run from source: `pip install -r requirements.txt` then `python app.py [logfile]`.
- `mavlog_core.py` holds all the parsing and export logic. It has no GUI code, so it can be scripted.
- `app.py` is the Tkinter GUI, using the Sun Valley theme, tkintermapview, matplotlib and tkinterdnd2.
