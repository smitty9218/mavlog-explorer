"""
mavlog_core.py - log analysis engine for MAVLink Log Explorer.

Reads ArduPilot DataFlash logs (.bin / .log) and MAVLink telemetry logs (.tlog)
with pymavlink and extracts a forensic summary: identifiers, timeline,
parameters, GPS track, statistics. Also provides CSV / KML / GPX / report export.
"""
from __future__ import annotations

import csv
import datetime as dt
import hashlib
import html
import io
import math
import os
import re
from collections import Counter, OrderedDict

os.environ.setdefault("MAVLINK20", "1")
os.environ.setdefault("MAVLINK_DIALECT", "ardupilotmega")

from pymavlink import mavutil  # noqa: E402

APP_NAME = "MAVLink Log Explorer"
APP_VERSION = "1.0.0"

try:
    from importlib.metadata import version as _pkg_version
    PYMAVLINK_VERSION = _pkg_version("pymavlink")
except Exception:  # pragma: no cover
    PYMAVLINK_VERSION = "unknown"

# --------------------------------------------------------------------------
# Lookup tables (ArduPilot)
# --------------------------------------------------------------------------
EV_NAMES = {
    7: "AP_STATE", 10: "ARMED", 11: "DISARMED", 15: "AUTO_ARMED", 17: "LAND_COMPLETE_MAYBE",
    18: "LAND_COMPLETE", 19: "LOST_GPS", 21: "FLIP_START", 22: "FLIP_END", 25: "SET_HOME",
    26: "SET_SIMPLE_ON", 27: "SET_SIMPLE_OFF", 28: "NOT_LANDED", 29: "SET_SUPERSIMPLE_ON",
    30: "AUTOTUNE_INITIALISED", 31: "AUTOTUNE_OFF", 32: "AUTOTUNE_RESTART", 33: "AUTOTUNE_SUCCESS",
    34: "AUTOTUNE_FAILED", 35: "AUTOTUNE_REACHED_LIMIT", 36: "AUTOTUNE_PILOT_TESTING",
    37: "AUTOTUNE_SAVEDGAINS", 38: "SAVE_TRIM", 39: "SAVEWP_ADD_WP", 41: "FENCE_ENABLE",
    42: "FENCE_DISABLE", 43: "ACRO_TRAINER_OFF", 44: "ACRO_TRAINER_LEVELING", 45: "ACRO_TRAINER_LIMITED",
    46: "GRIPPER_GRAB", 47: "GRIPPER_RELEASE", 49: "PARACHUTE_DISABLED", 50: "PARACHUTE_ENABLED",
    51: "PARACHUTE_RELEASED", 52: "LANDING_GEAR_DEPLOYED", 53: "LANDING_GEAR_RETRACTED",
    54: "MOTORS_EMERGENCY_STOPPED", 55: "MOTORS_EMERGENCY_STOP_CLEARED", 56: "MOTORS_INTERLOCK_DISABLED",
    57: "MOTORS_INTERLOCK_ENABLED", 58: "ROTOR_RUNUP_COMPLETE", 59: "ROTOR_SPEED_BELOW_CRITICAL",
    60: "EKF_ALT_RESET", 61: "LAND_CANCELLED_BY_PILOT", 62: "EKF_YAW_RESET",
    63: "AVOIDANCE_ADSB_ENABLE", 64: "AVOIDANCE_ADSB_DISABLE", 65: "AVOIDANCE_PROXIMITY_ENABLE",
    66: "AVOIDANCE_PROXIMITY_DISABLE", 67: "GPS_PRIMARY_CHANGED", 71: "ZIGZAG_STORE_A",
    72: "ZIGZAG_STORE_B", 73: "LAND_REPO_ACTIVE", 74: "STANDBY_ENABLE", 75: "STANDBY_DISABLE",
    80: "FENCE_FLOOR_ENABLE", 81: "FENCE_FLOOR_DISABLE", 85: "EK3_SOURCES_SET_TO_PRIMARY",
    86: "EK3_SOURCES_SET_TO_SECONDARY", 87: "EK3_SOURCES_SET_TO_TERTIARY", 90: "AIRSPEED_PRIMARY_CHANGED",
    163: "SURFACED", 164: "NOT_SURFACED", 165: "BOTTOMED", 166: "NOT_BOTTOMED",
}
ERR_SUBSYS = {
    1: "MAIN", 2: "RADIO", 3: "COMPASS", 4: "OPTFLOW", 5: "FAILSAFE_RADIO", 6: "FAILSAFE_BATT",
    7: "FAILSAFE_GPS", 8: "FAILSAFE_GCS", 9: "FAILSAFE_FENCE", 10: "FLIGHT_MODE", 11: "GPS",
    12: "CRASH_CHECK", 13: "FLIP", 14: "AUTOTUNE", 15: "PARACHUTES", 16: "EKFCHECK",
    17: "FAILSAFE_EKFINAV", 18: "BARO", 19: "CPU", 20: "FAILSAFE_ADSB", 21: "TERRAIN",
    22: "NAVIGATION", 23: "FAILSAFE_TERRAIN", 24: "EKF_PRIMARY", 25: "THRUST_LOSS_CHECK",
    26: "FAILSAFE_SENSORS", 27: "FAILSAFE_LEAK", 28: "PILOT_INPUT", 29: "FAILSAFE_VIBE",
    30: "INTERNAL_ERROR", 31: "FAILSAFE_DEADRECKON",
}
MODE_REASON = {
    0: "Unknown", 1: "RC command", 2: "GCS command", 3: "Radio failsafe", 4: "Battery failsafe",
    5: "GCS failsafe", 6: "EKF failsafe", 7: "GPS glitch", 8: "Mission end", 9: "Throttle land escape",
    10: "Fence breached", 11: "Terrain failsafe", 12: "Brake timeout", 13: "Flip complete",
    14: "Avoidance", 15: "Avoidance recovery", 16: "Throw complete", 17: "Terminate", 18: "Toy mode",
    19: "Crash failsafe", 20: "Soaring FBWB w/ motor", 21: "Soaring thermal detected",
    22: "Soaring thermal estimate deteriorated", 23: "VTOL failed transition", 24: "VTOL failed takeoff",
    25: "Failsafe", 26: "Initialised", 27: "Surface complete", 28: "Bad depth", 29: "Leak failsafe",
    30: "Servo test", 31: "Startup", 32: "Scripting", 33: "Unavailable",
}
SEVERITY = ["EMERGENCY", "ALERT", "CRITICAL", "ERROR", "WARNING", "NOTICE", "INFO", "DEBUG"]

# Parameters that identify the aircraft or record its history
ID_PARAMS = ["SYSID_THISMAV", "SYSID_MYGCS", "BRD_SERIAL_NUM", "BRD_TYPE", "FRAME_CLASS", "FRAME_TYPE",
             "Q_ENABLE", "Q_FRAME_CLASS", "STAT_BOOTCNT", "STAT_FLTTIME", "STAT_RUNTIME", "STAT_RESET",
             "FORMAT_VERSION", "GPS_TYPE", "GPS1_TYPE", "LOG_BITMASK", "FENCE_ENABLE", "RC_PROTOCOLS",
             "SERIAL1_PROTOCOL", "SERIAL2_PROTOCOL", "CAN_P1_DRIVER", "RID_ENABLE", "DID_ENABLE", "DID_UAS_ID"]

RE_FW = re.compile(r"^(?:APM:)?(Ardu\w+|Copter|Plane|Rover|Sub|Blimp|AntennaTracker|Tracker|PX4\w*)\s+V?(\d[\w.\-]*)\s*\(([0-9a-fA-F]+)\)")
RE_NUTTX = re.compile(r"^PX4:\s*(\S+)\s+NuttX:\s*(\S+)")
RE_UID = re.compile(r"^(\S+)\s+([0-9A-F]{8}(?:\s+[0-9A-F]{8}){2,3})\s*$")
RE_CHIBI = re.compile(r"^ChibiOS:\s*(\S+)")
RE_FRAME = re.compile(r"^Frame:\s*(.+)$")
RE_IOMCU = re.compile(r"^IOMCU:\s*(.+)$")

MAV_TYPES = {getattr(mavutil.mavlink, n): n[len("MAV_TYPE_"):] for n in dir(mavutil.mavlink) if n.startswith("MAV_TYPE_")}
MAV_AUTOPILOTS = {getattr(mavutil.mavlink, n): n[len("MAV_AUTOPILOT_"):] for n in dir(mavutil.mavlink) if n.startswith("MAV_AUTOPILOT_")}

TRACK_TYPES_DF = {"GPS", "POS"}
TRACK_TYPES_TLOG = {"GLOBAL_POSITION_INT", "GPS_RAW_INT"}


def fmt_time(ts: float | None, with_ms: bool = False) -> str:
    if ts is None:
        return "—"
    t = dt.datetime.fromtimestamp(ts, dt.timezone.utc)
    if with_ms:
        return t.strftime("%Y-%m-%d %H:%M:%S.") + f"{t.microsecond // 1000:03d} UTC"
    return t.strftime("%Y-%m-%d %H:%M:%S UTC")


# Unit scaling for common MAVLink telemetry fields (raw integer units -> human units)
SCALE = {
    ("GLOBAL_POSITION_INT", "lat"): (1e-7, "deg"), ("GLOBAL_POSITION_INT", "lon"): (1e-7, "deg"),
    ("GLOBAL_POSITION_INT", "alt"): (1e-3, "m"), ("GLOBAL_POSITION_INT", "relative_alt"): (1e-3, "m"),
    ("GLOBAL_POSITION_INT", "vx"): (0.01, "m/s"), ("GLOBAL_POSITION_INT", "vy"): (0.01, "m/s"),
    ("GLOBAL_POSITION_INT", "vz"): (0.01, "m/s"), ("GLOBAL_POSITION_INT", "hdg"): (0.01, "deg"),
    ("GPS_RAW_INT", "lat"): (1e-7, "deg"), ("GPS_RAW_INT", "lon"): (1e-7, "deg"), ("GPS_RAW_INT", "alt"): (1e-3, "m"),
    ("GPS_RAW_INT", "vel"): (0.01, "m/s"), ("GPS_RAW_INT", "eph"): (0.01, ""), ("GPS_RAW_INT", "cog"): (0.01, "deg"),
    ("SYS_STATUS", "voltage_battery"): (1e-3, "V"), ("SYS_STATUS", "current_battery"): (0.01, "A"),
    ("ATTITUDE", "roll"): (57.29578, "deg"), ("ATTITUDE", "pitch"): (57.29578, "deg"), ("ATTITUDE", "yaw"): (57.29578, "deg"),
    ("ATTITUDE", "rollspeed"): (57.29578, "deg/s"), ("ATTITUDE", "pitchspeed"): (57.29578, "deg/s"),
    ("ATTITUDE", "yawspeed"): (57.29578, "deg/s"), ("BATTERY_STATUS", "current_battery"): (0.01, "A"),
    ("VFR_HUD", "alt"): (1, "m"), ("VFR_HUD", "groundspeed"): (1, "m/s"), ("VFR_HUD", "airspeed"): (1, "m/s"),
    ("CTUN", "Alt"): (1, "m"), ("POS", "RelHomeAlt"): (1, "m"), ("GPS", "Alt"): (1, "m"), ("GPS", "Spd"): (1, "m/s"),
    ("BAT", "Volt"): (1, "V"), ("BAT", "Curr"): (1, "A"), ("ATT", "Roll"): (1, "deg"), ("ATT", "Pitch"): (1, "deg"),
    ("ATT", "Yaw"): (1, "deg"),
}


def fmt_dur(sec: float | None) -> str:
    if sec is None:
        return "—"
    sec = int(round(sec))
    h, r = divmod(sec, 3600)
    m, s = divmod(r, 60)
    return f"{h}h {m:02d}m {s:02d}s" if h else f"{m}m {s:02d}s"


def haversine(lat1, lon1, lat2, lon2):
    r = 6371008.8
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(min(1.0, a)))


def file_hashes(path, progress=None):
    sha, md5 = hashlib.sha256(), hashlib.md5()
    size = os.path.getsize(path) or 1
    done = 0
    with open(path, "rb") as f:
        while True:
            b = f.read(4 * 1024 * 1024)
            if not b:
                break
            sha.update(b)
            md5.update(b)
            done += len(b)
            if progress:
                progress(done / size)
    return sha.hexdigest(), md5.hexdigest()


def open_log(path):
    """Open a log with pymavlink. Returns (connection, kind)."""
    ext = os.path.splitext(path)[1].lower()
    if ext in (".bin", ".log", ".px4log") or _looks_like_dataflash(path):
        kind = "DataFlash log"
    else:
        kind = "Telemetry log (tlog)"
    conn = mavutil.mavlink_connection(path, robust_parsing=True, dialect="ardupilotmega",
                                      notimestamps=False)
    return conn, kind


def _looks_like_dataflash(path):
    try:
        with open(path, "rb") as f:
            head = f.read(3)
        return head[:2] == b"\xa3\x95"
    except OSError:
        return False


def _progress_of(conn):
    try:
        return conn.offset / max(1, conn.data_len)
    except Exception:
        return None


class LogAnalysis:
    """Single-pass forensic analysis of one log file."""

    def __init__(self, path: str):
        self.path = os.path.abspath(path)
        self.name = os.path.basename(path)
        self.size = os.path.getsize(path)
        self.kind = ""
        self.sha256 = self.md5 = ""
        self.analyzed_at = dt.datetime.now(dt.timezone.utc)
        self.counts: Counter = Counter()
        self.fields: dict[str, list[str]] = {}
        self.ident: "OrderedDict[str, str]" = OrderedDict()
        self.ver_fields: dict = {}
        self.params: "OrderedDict[str, float]" = OrderedDict()
        self.param_changes: list[tuple] = []      # (t, name, old, new)
        self.events: list[dict] = []              # {t, kind, text, level}
        self.modes: list[tuple] = []              # (t, mode, reason)
        self.arm_periods: list[list] = []         # [t_arm, t_disarm]
        self.track: list[tuple] = []              # (t, lat, lon, alt_msl, alt_rel, speed)
        self.track_source = ""
        self.home = None                          # (lat, lon, alt)
        self.battery: list[tuple] = []            # (t, volt, curr, mah)
        self.first_ts = self.last_ts = None
        self.time_basis = ""
        self.gcs_ids: set = set()
        self.vehicle_sysid = None
        self.stats: "OrderedDict[str, str]" = OrderedDict()
        self.errors: list[str] = []

    # ------------------------------------------------------------------
    def run(self, progress=None, cancel=None):
        def prog(stage, frac):
            if progress:
                progress(stage, frac)

        prog("Hashing file (SHA-256 / MD5)…", 0)
        self.sha256, self.md5 = file_hashes(self.path, lambda f: prog("Hashing file (SHA-256 / MD5)…", f * 0.15))

        conn, self.kind = open_log(self.path)
        is_df = self.kind.startswith("DataFlash")
        self.time_basis = ("Times are UTC, derived from the autopilot's GPS clock (GPS week + ms)."
                           if is_df else
                           "Times are the ground station computer's clock when each packet was received.")
        last_mode = None
        armed = None
        n = 0
        gps_has_time = False
        df_track_gps, df_track_pos = [], []
        tl_track_gpi, tl_track_raw = [], []
        while True:
            try:
                msg = conn.recv_match()
            except Exception as e:  # corrupt data
                self.errors.append(f"Read error: {e}")
                break
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "BAD_DATA":
                self.counts["BAD_DATA"] += 1
                continue
            n += 1
            if n % 5000 == 0:
                if cancel and cancel():
                    raise RuntimeError("Cancelled")
                p = _progress_of(conn)
                if p is not None:
                    prog("Reading messages…", 0.15 + 0.8 * p)
            self.counts[mtype] += 1
            if mtype not in self.fields:
                try:
                    self.fields[mtype] = list(msg.get_fieldnames())
                except Exception:
                    self.fields[mtype] = []
            ts = getattr(msg, "_timestamp", None)
            if mtype in ("FMT", "FMTU", "UNIT", "MULT"):
                continue
            if ts and ts > 946684800:  # ignore pre-2000 junk
                if self.first_ts is None:
                    self.first_ts = ts
                self.last_ts = ts

            # flight mode changes (pymavlink tracks this for both formats)
            fm = getattr(conn, "flightmode", None)
            if fm and fm != last_mode and fm != "UNKNOWN":
                reason = ""
                if mtype == "MODE":
                    rsn = getattr(msg, "Rsn", 0)
                    reason = MODE_REASON.get(rsn, f"reason {rsn}") if rsn else ""
                self.modes.append((ts, fm, reason))
                self.events.append({"t": ts, "kind": "MODE", "text": f"Mode → {fm}" + (f"  ({reason})" if reason else ""), "level": "info"})
                last_mode = fm

            if is_df:
                armed = self._handle_df(msg, mtype, ts, armed, df_track_gps, df_track_pos)
                if mtype == "GPS" and getattr(msg, "GWk", 0):
                    gps_has_time = True
            else:
                armed = self._handle_tlog(msg, mtype, ts, armed, tl_track_gpi, tl_track_raw)

        try:
            conn.close()
        except Exception:
            pass

        if is_df:
            self.track = df_track_gps or df_track_pos
            self.track_source = "GPS" if df_track_gps else ("POS (EKF estimate)" if df_track_pos else "")
            if not gps_has_time:
                self.time_basis = ("No GPS time found in this log — times are relative to autopilot boot "
                                   "and the dates shown are NOT real-world dates.")
        else:
            self.track = tl_track_gpi or tl_track_raw
            self.track_source = "GLOBAL_POSITION_INT" if tl_track_gpi else ("GPS_RAW_INT" if tl_track_raw else "")
        if self.arm_periods and self.arm_periods[-1][1] is None:
            self.arm_periods[-1][1] = self.last_ts
        self._finish()
        prog("Done", 1.0)
        return self

    # ------------------------------------------------------------------
    def _arm(self, ts, is_armed, armed, source):
        if is_armed == armed:
            return armed
        if is_armed:
            self.arm_periods.append([ts, None])
            self.events.append({"t": ts, "kind": "ARM", "text": f"ARMED ({source})", "level": "warn"})
        else:
            if self.arm_periods and self.arm_periods[-1][1] is None:
                self.arm_periods[-1][1] = ts
            if armed is not None:
                self.events.append({"t": ts, "kind": "ARM", "text": f"DISARMED ({source})", "level": "warn"})
        return is_armed

    def _ident_text(self, text):
        """Pull identifiers out of firmware banner text (MSG / STATUSTEXT). Returns True for banner lines."""
        text = text.strip()
        self._ident_text2(text)
        return any(r.match(text) for r in (RE_FW, RE_UID, RE_CHIBI, RE_FRAME, RE_IOMCU, RE_NUTTX))

    def _ident_text2(self, text):
        m = RE_FW.match(text)
        if m and "Vehicle firmware" not in self.ident:
            self.ident["Vehicle firmware"] = m.group(1)
            self.ident["Firmware version"] = m.group(2)
            self.ident["Firmware git hash"] = m.group(3)
            self.ident["Firmware banner"] = text
            return
        m = RE_UID.match(text)
        if m and "Board UID (serial)" not in self.ident:
            self.ident["Flight controller board"] = m.group(1)
            self.ident["Board UID (serial)"] = m.group(2)
            return
        m = RE_CHIBI.match(text)
        if m:
            self.ident.setdefault("ChibiOS build", m.group(1))
            return
        m = RE_NUTTX.match(text)
        if m:
            self.ident.setdefault("PX4 / NuttX build", f"{m.group(1)} / {m.group(2)}")
            return
        m = RE_FRAME.match(text)
        if m:
            self.ident.setdefault("Frame", m.group(1))
            return
        m = RE_IOMCU.match(text)
        if m:
            self.ident.setdefault("IOMCU", m.group(1))

    def _param(self, ts, name, value):
        name = name.strip("\x00 ") if isinstance(name, str) else str(name)
        if name in self.params and self.params[name] != value:
            self.param_changes.append((ts, name, self.params[name], value))
            self.events.append({"t": ts, "kind": "PARAM", "text": f"{name}: {self.params[name]:g} → {value:g}", "level": "info"})
        self.params[name] = value

    def _handle_df(self, msg, mtype, ts, armed, trk_gps, trk_pos):
        if mtype == "MSG":
            text = str(getattr(msg, "Message", ""))
            banner = self._ident_text(text)
            lvl = "info" if banner else "error" if re.search(r"fail|error|crash|critical|emergency|lost|bad", text, re.I) else "info"
            self.events.append({"t": ts, "kind": "MESSAGE", "text": text, "level": lvl})
        elif mtype == "VER":
            self.ver_fields = {k: getattr(msg, k) for k in msg.get_fieldnames() if k != "TimeUS"}
        elif mtype == "PARM":
            self._param(ts, msg.Name, float(msg.Value))
        elif mtype == "EV":
            eid = int(msg.Id)
            name = EV_NAMES.get(eid, f"Event {eid}")
            if eid in (10, 15):
                armed = self._arm(ts, True, armed, "EV")
            elif eid == 11:
                armed = self._arm(ts, False, armed, "EV")
            else:
                self.events.append({"t": ts, "kind": "EVENT", "text": name, "level": "warn" if "LOST" in name or "STOP" in name else "info"})
        elif mtype == "ARM":
            st = getattr(msg, "ArmState", None)
            if st is not None:
                armed = self._arm(ts, bool(st), armed, "ARM")
        elif mtype == "ERR":
            sub, code = int(msg.Subsys), int(msg.ECode)
            sname = ERR_SUBSYS.get(sub, f"Subsystem {sub}")
            if code == 0:
                self.events.append({"t": ts, "kind": "ERROR", "text": f"{sname}: cleared (code 0)", "level": "info"})
            else:
                self.events.append({"t": ts, "kind": "ERROR", "text": f"{sname}: error code {code}", "level": "error"})
        elif mtype == "GPS":
            inst = getattr(msg, "I", getattr(msg, "Instance", 0))
            if inst == 0 and getattr(msg, "Status", 0) >= 3 and (msg.Lat or msg.Lng):
                trk_gps.append((ts, float(msg.Lat), float(msg.Lng), float(msg.Alt), None, float(getattr(msg, "Spd", 0) or 0)))
        elif mtype == "POS":
            if msg.Lat or msg.Lng:
                trk_pos.append((ts, float(msg.Lat), float(msg.Lng), float(msg.Alt), float(getattr(msg, "RelHomeAlt", 0) or 0), None))
        elif mtype == "ORGN":
            t = getattr(msg, "Type", 0)
            if t == 1 or self.home is None:
                self.home = (float(msg.Lat), float(msg.Lng), float(msg.Alt))
        elif mtype in ("BAT", "CURR"):
            inst = getattr(msg, "Inst", getattr(msg, "Instance", 0))
            if inst == 0:
                volt = getattr(msg, "Volt", None)
                curr = getattr(msg, "Curr", None)
                mah = getattr(msg, "CurrTot", None)
                if volt is not None:
                    self.battery.append((ts, float(volt), float(curr or 0), float(mah or 0)))
        return armed

    def _handle_tlog(self, msg, mtype, ts, armed, trk_gpi, trk_raw):
        src = msg.get_srcSystem() if hasattr(msg, "get_srcSystem") else None
        if mtype == "HEARTBEAT":
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS or msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                if src is not None:
                    self.gcs_ids.add(src)
                return armed
            if self.vehicle_sysid is None:
                self.vehicle_sysid = src
                self.ident["Vehicle system ID"] = str(src)
                self.ident["Vehicle type"] = MAV_TYPES.get(msg.type, str(msg.type))
                self.ident["Autopilot"] = MAV_AUTOPILOTS.get(msg.autopilot, str(msg.autopilot))
            if src == self.vehicle_sysid:
                is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                armed = self._arm(ts, is_armed, armed, "HEARTBEAT")
            return armed
        if self.vehicle_sysid is not None and src is not None and src != self.vehicle_sysid and src in self.gcs_ids:
            return armed  # traffic from the ground station
        if mtype == "STATUSTEXT":
            text = str(msg.text)
            banner = self._ident_text(text)
            sev = int(getattr(msg, "severity", 6))
            lvl = "info" if banner else ("error" if sev <= 3 else ("warn" if sev == 4 else "info"))
            self.events.append({"t": ts, "kind": SEVERITY[sev] if 0 <= sev < 8 else "TEXT", "text": text, "level": lvl})
        elif mtype == "AUTOPILOT_VERSION":
            v = msg.flight_sw_version
            self.ident["Firmware version (AUTOPILOT_VERSION)"] = f"{(v >> 24) & 0xff}.{(v >> 16) & 0xff}.{(v >> 8) & 0xff} (type {v & 0xff})"
            try:
                gh = bytes(msg.flight_custom_version).hex() if not isinstance(msg.flight_custom_version, str) else msg.flight_custom_version
                self.ident["Firmware git hash (AUTOPILOT_VERSION)"] = gh[:8]
            except Exception:
                pass
            self.ident["Hardware UID"] = f"{msg.uid:016X}" if msg.uid else "—"
            uid2 = getattr(msg, "uid2", None)
            if uid2 and any(uid2):
                self.ident["Hardware UID2"] = bytes(uid2).hex().upper()
            self.ident["Board version"] = str(msg.board_version)
            self.ident["Vendor / Product ID"] = f"0x{msg.vendor_id:04X} / 0x{msg.product_id:04X}"
        elif mtype == "PARAM_VALUE":
            self._param(ts, str(msg.param_id), float(msg.param_value))
        elif mtype == "GLOBAL_POSITION_INT":
            if msg.lat or msg.lon:
                spd = math.hypot(msg.vx, msg.vy) / 100.0
                trk_gpi.append((ts, msg.lat * 1e-7, msg.lon * 1e-7, msg.alt / 1000.0, msg.relative_alt / 1000.0, spd))
        elif mtype == "GPS_RAW_INT":
            if msg.fix_type >= 3 and (msg.lat or msg.lon):
                spd = msg.vel / 100.0 if msg.vel != 65535 else None
                trk_raw.append((ts, msg.lat * 1e-7, msg.lon * 1e-7, msg.alt / 1000.0, None, spd))
        elif mtype == "HOME_POSITION":
            self.home = (msg.latitude * 1e-7, msg.longitude * 1e-7, msg.altitude / 1000.0)
        elif mtype == "SYS_STATUS":
            if msg.voltage_battery not in (0, 65535):
                mah = self.battery[-1][3] if self.battery else 0
                self.battery.append((ts, msg.voltage_battery / 1000.0, max(0, msg.current_battery) / 100.0, mah))
        elif mtype == "BATTERY_STATUS":
            if getattr(msg, "id", 0) == 0 and msg.current_consumed >= 0 and self.battery:
                t, v, c, _ = self.battery[-1]
                self.battery[-1] = (t, v, c, float(msg.current_consumed))
        return armed

    # ------------------------------------------------------------------
    def _finish(self):
        # relative altitude for DataFlash GPS track
        if self.track and self.track[0][4] is None:
            base = self.home[2] if self.home else self.track[0][3]
            self.track = [(t, la, lo, a, a - base, s) for (t, la, lo, a, _, s) in self.track]
        if self.home is None and self.track:
            t0 = self.arm_periods[0][0] if self.arm_periods else None
            p = self.point_at(t0) if t0 else self.track[0]
            self.home = (p[1], p[2], p[3])
            self.home_note = "estimated (first position after arming)"
        else:
            self.home_note = "recorded by autopilot" if self.home else ""

        # identifying params
        for k in ID_PARAMS:
            if k in self.params:
                v = self.params[k]
                self.ident.setdefault(f"Param {k}", f"{v:g}")
        if self.vehicle_sysid is None and "SYSID_THISMAV" in self.params:
            self.ident.setdefault("Vehicle system ID", f"{self.params['SYSID_THISMAV']:g}")
        if self.gcs_ids:
            self.ident["Ground station system ID(s)"] = ", ".join(str(x) for x in sorted(self.gcs_ids))
        for k, v in self.ver_fields.items():
            self.ident[f"VER.{k}"] = str(v)
        if "STAT_FLTTIME" in self.params:
            self.ident["Lifetime flight time (STAT_FLTTIME)"] = fmt_dur(self.params["STAT_FLTTIME"])
        if "STAT_RUNTIME" in self.params:
            self.ident["Lifetime powered-on time (STAT_RUNTIME)"] = fmt_dur(self.params["STAT_RUNTIME"])

        self.events.sort(key=lambda e: e["t"] or 0)

        s = self.stats
        s["Log start"] = fmt_time(self.first_ts)
        s["Log end"] = fmt_time(self.last_ts)
        s["Log duration"] = fmt_dur((self.last_ts - self.first_ts) if self.first_ts and self.last_ts else None)
        armed_total = sum((b - a) for a, b in self.arm_periods if a and b)
        s["Armed periods"] = str(len(self.arm_periods))
        s["Total armed time"] = fmt_dur(armed_total) if self.arm_periods else "—"
        if self.arm_periods:
            s["First arm"] = fmt_time(self.arm_periods[0][0])
            s["Last disarm"] = fmt_time(self.arm_periods[-1][1])
        s["Flight modes used"] = ", ".join(OrderedDict.fromkeys(m for _, m, _ in self.modes)) or "—"
        if self.track:
            dist = sum(haversine(a[1], a[2], b[1], b[2]) for a, b in zip(self.track, self.track[1:])
                       if haversine(a[1], a[2], b[1], b[2]) < 500)
            s["Position source"] = self.track_source
            s["Track points"] = f"{len(self.track):,}"
            s["Distance travelled"] = f"{dist / 1000:.2f} km ({dist * 3.28084:,.0f} ft)"
            alts = [p[4] for p in self.track if p[4] is not None]
            if alts:
                s["Max altitude above home"] = f"{max(alts):.1f} m ({max(alts) * 3.28084:.0f} ft)"
            msl = [p[3] for p in self.track if p[3] is not None]
            if msl:
                s["Max altitude (MSL)"] = f"{max(msl):.1f} m"
            spds = [p[5] for p in self.track if p[5] is not None]
            if spds:
                s["Max ground speed"] = f"{max(spds):.1f} m/s ({max(spds) * 2.23694:.0f} mph)"
            far = max(haversine(self.home[0], self.home[1], p[1], p[2]) for p in self.track) if self.home else None
            if far is not None:
                s["Max distance from home"] = f"{far:.0f} m ({far * 3.28084:,.0f} ft)"
        if self.home:
            s["Home / launch point"] = f"{self.home[0]:.7f}, {self.home[1]:.7f}  ({self.home_note})"
        to, ld = self.takeoff_landing()
        if to:
            s["Takeoff position"] = f"{to[1]:.7f}, {to[2]:.7f}  at {fmt_time(to[0])}"
        if ld:
            s["Landing / last position"] = f"{ld[1]:.7f}, {ld[2]:.7f}  at {fmt_time(ld[0])}"
        if self.battery:
            v = [b[1] for b in self.battery if b[1] > 0.5]
            if v:
                s["Battery voltage (start → min)"] = f"{v[0]:.2f} V → {min(v):.2f} V"
            s["Max current"] = f"{max(b[2] for b in self.battery):.1f} A"
            if self.battery[-1][3]:
                s["Energy consumed"] = f"{self.battery[-1][3]:.0f} mAh"
        errs = sum(1 for e in self.events if e["level"] == "error")
        s["Errors / warnings flagged"] = str(errs)
        s["Parameter count"] = str(len(self.params))
        s["Parameter changes during log"] = str(len(self.param_changes))
        s["Message types"] = str(len(self.counts))
        s["Total messages"] = f"{sum(self.counts.values()):,}"
        if self.counts.get("BAD_DATA"):
            s["Corrupt / unreadable records"] = f"{self.counts['BAD_DATA']:,}"

    # ------------------------------------------------------------------
    def point_at(self, ts):
        """Track point closest to (at or after) ts."""
        if not self.track or ts is None:
            return None
        lo, hi = 0, len(self.track) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if self.track[mid][0] < ts:
                lo = mid + 1
            else:
                hi = mid
        return self.track[lo]

    def mode_at(self, ts):
        cur = "—"
        for t, m, _ in self.modes:
            if t is not None and t <= ts:
                cur = m
            else:
                break
        return cur

    def takeoff_landing(self):
        if not self.track:
            return None, None
        if self.arm_periods:
            to = self.point_at(self.arm_periods[0][0])
            end = self.arm_periods[-1][1] or self.track[-1][0]
            ld = [p for p in self.track if p[0] <= end]
            return to, (ld[-1] if ld else self.track[-1])
        return self.track[0], self.track[-1]

    def t_plus(self, ts):
        if ts is None or self.first_ts is None:
            return ""
        return fmt_dur(ts - self.first_ts)

    # ------------------------------------------------------------------
    # On-demand message access (re-reads the file filtered by type)
    def iter_messages(self, mtype, limit=None, cancel=None):
        conn, _ = open_log(self.path)
        n = 0
        try:
            while True:
                msg = conn.recv_match(type=mtype)
                if msg is None:
                    break
                yield msg
                n += 1
                if limit and n >= limit:
                    break
                if cancel and n % 2000 == 0 and cancel():
                    break
        finally:
            try:
                conn.close()
            except Exception:
                pass

    def columns_for(self, mtype):
        cols = ["UTC time", "T+ (s)"] + [f for f in self.fields.get(mtype, [])]
        if not self.kind.startswith("DataFlash"):
            cols.insert(2, "SysID")
        return cols

    def row_for(self, msg, cols):
        ts = getattr(msg, "_timestamp", None)
        row = [fmt_time(ts, True) if ts else "", f"{ts - self.first_ts:.3f}" if ts and self.first_ts else ""]
        if "SysID" in cols:
            row.append(msg.get_srcSystem())
        for f in cols[len(row):]:
            v = getattr(msg, f, "")
            if isinstance(v, (bytes, bytearray)):
                v = v.hex()
            elif isinstance(v, (list, tuple)):
                v = " ".join(str(x) for x in v)
            elif isinstance(v, float):
                v = f"{v:.7g}"
            row.append(v)
        return row

    def series(self, mtype, field, cancel=None):
        xs, ys = [], []
        for msg in self.iter_messages(mtype, cancel=cancel):
            v = getattr(msg, field, None)
            ts = getattr(msg, "_timestamp", None)
            if ts is None or not isinstance(v, (int, float)):
                continue
            if mtype in ("GPS", "BAT") and getattr(msg, "I", getattr(msg, "Inst", 0)) not in (0, None):
                continue
            xs.append(ts)
            ys.append(v)
        return xs, ys

    # ------------------------------------------------------------------
    # Exports
    def export_csv(self, mtype, out_path, cancel=None):
        cols = self.columns_for(mtype)
        n = 0
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(cols)
            for msg in self.iter_messages(mtype, cancel=cancel):
                w.writerow(self.row_for(msg, cols))
                n += 1
        return n

    def export_params_csv(self, out_path):
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["Name", "Value (last seen)"])
            for k in sorted(self.params):
                w.writerow([k, f"{self.params[k]:.7g}"])
            if self.param_changes:
                w.writerow([])
                w.writerow(["Changes during log: UTC time", "Name", "Old", "New"])
                for t, n, o, v in self.param_changes:
                    w.writerow([fmt_time(t, True), n, f"{o:.7g}", f"{v:.7g}"])

    def export_events_csv(self, out_path):
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["UTC time", "T+", "Type", "Detail"])
            for e in self.events:
                w.writerow([fmt_time(e["t"], True), self.t_plus(e["t"]), e["kind"], e["text"]])

    def export_track_csv(self, out_path):
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["UTC time", "Latitude", "Longitude", "Alt MSL (m)", "Alt above home (m)", "Ground speed (m/s)", "Flight mode"])
            for t, la, lo, a, r, s in self.track:
                w.writerow([fmt_time(t, True), f"{la:.7f}", f"{lo:.7f}", f"{a:.2f}", "" if r is None else f"{r:.2f}",
                            "" if s is None else f"{s:.2f}", self.mode_at(t)])

    def export_kml(self, out_path):
        def iso(t):
            return dt.datetime.fromtimestamp(t, dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")
        x = html.escape
        pts = self.track
        lines = ['<?xml version="1.0" encoding="UTF-8"?>',
                 '<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:gx="http://www.google.com/kml/ext/2.2"><Document>',
                 f"<name>{x(self.name)}</name>",
                 f"<description>{x(APP_NAME)} {APP_VERSION} — SHA-256 {self.sha256}</description>",
                 '<Style id="trk"><LineStyle><color>ff0000ff</color><width>3</width></LineStyle></Style>',
                 '<Style id="home"><IconStyle><color>ff00ff00</color><Icon><href>http://maps.google.com/mapfiles/kml/paddle/H.png</href></Icon></IconStyle></Style>',
                 '<Style id="end"><IconStyle><color>ff0000ff</color><Icon><href>http://maps.google.com/mapfiles/kml/paddle/red-circle.png</href></Icon></IconStyle></Style>',
                 '<Style id="mode"><IconStyle><scale>0.7</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/placemark_circle.png</href></Icon></IconStyle></Style>']
        if pts:
            lines.append('<Placemark><name>Flight path</name><styleUrl>#trk</styleUrl><gx:Track><altitudeMode>absolute</altitudeMode>')
            step = max(1, len(pts) // 20000)
            sel = pts[::step]
            lines += [f"<when>{iso(p[0])}</when>" for p in sel]
            lines += [f"<gx:coord>{p[2]:.7f} {p[1]:.7f} {p[3]:.2f}</gx:coord>" for p in sel]
            lines.append("</gx:Track></Placemark>")
        if self.home:
            lines.append(f'<Placemark><name>Home / launch</name><styleUrl>#home</styleUrl><Point><coordinates>{self.home[1]:.7f},{self.home[0]:.7f},0</coordinates></Point></Placemark>')
        to, ld = self.takeoff_landing()
        if ld:
            lines.append(f'<Placemark><name>Landing / last position</name><TimeStamp><when>{iso(ld[0])}</when></TimeStamp><styleUrl>#end</styleUrl><Point><coordinates>{ld[2]:.7f},{ld[1]:.7f},0</coordinates></Point></Placemark>')
        lines.append("<Folder><name>Flight mode changes</name>")
        for t, m, r in self.modes:
            p = self.point_at(t)
            if p:
                lines.append(f'<Placemark><name>{x(m)}</name><description>{x(fmt_time(t))} {x(r)}</description><TimeStamp><when>{iso(t)}</when></TimeStamp><styleUrl>#mode</styleUrl><Point><coordinates>{p[2]:.7f},{p[1]:.7f},0</coordinates></Point></Placemark>')
        lines.append("</Folder></Document></kml>")
        with open(out_path, "w", encoding="utf-8") as f:
            f.write("\n".join(lines))

    def export_gpx(self, out_path):
        def iso(t):
            return dt.datetime.fromtimestamp(t, dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        out = ['<?xml version="1.0" encoding="UTF-8"?>',
               f'<gpx version="1.1" creator="{APP_NAME} {APP_VERSION}" xmlns="http://www.topografix.com/GPX/1/1">',
               f"<trk><name>{html.escape(self.name)}</name><trkseg>"]
        for t, la, lo, a, _, _ in self.track:
            out.append(f'<trkpt lat="{la:.7f}" lon="{lo:.7f}"><ele>{a:.2f}</ele><time>{iso(t)}</time></trkpt>')
        out.append("</trkseg></trk></gpx>")
        with open(out_path, "w", encoding="utf-8") as f:
            f.write("\n".join(out))

    def track_png(self):
        """Small PNG of the flight path (no internet needed)."""
        if not self.track:
            return None
        from matplotlib.figure import Figure
        fig = Figure(figsize=(6.5, 5), dpi=110)
        ax = fig.add_subplot(111)
        lats = [p[1] for p in self.track]
        lons = [p[2] for p in self.track]
        ax.plot(lons, lats, color="#d62728", lw=1.6)
        to, ld = self.takeoff_landing()
        if self.home:
            ax.plot(self.home[1], self.home[0], "o", color="#2ca02c", ms=9, label="Home")
        if ld:
            ax.plot(ld[2], ld[1], "s", color="#1f77b4", ms=8, label="Landing / last")
        ax.set_aspect(1 / math.cos(math.radians(sum(lats) / len(lats))))
        ax.set_xlabel("Longitude")
        ax.set_ylabel("Latitude")
        ax.ticklabel_format(useOffset=False)
        ax.grid(alpha=.3)
        ax.legend(loc="best", fontsize=8)
        fig.tight_layout()
        buf = io.BytesIO()
        fig.savefig(buf, format="png")
        return buf.getvalue()

    def export_report(self, out_path, examiner="", case=""):
        import base64
        e = html.escape
        png = self.track_png()
        rows = lambda d: "".join(f"<tr><th>{e(str(k))}</th><td>{e(str(v))}</td></tr>" for k, v in d.items())
        ev_rows = "".join(
            f'<tr class="{x["level"]}"><td>{e(fmt_time(x["t"], True))}</td><td>{e(self.t_plus(x["t"]))}</td><td>{e(x["kind"])}</td><td>{e(x["text"])}</td></tr>'
            for x in self.events)
        mode_rows = "".join(f"<tr><td>{e(fmt_time(t, True))}</td><td>{e(self.t_plus(t))}</td><td>{e(m)}</td><td>{e(r)}</td></tr>" for t, m, r in self.modes)
        evidence = OrderedDict([
            ("File name", self.name), ("Full path", self.path), ("File size", f"{self.size:,} bytes"),
            ("Log format", self.kind), ("SHA-256", self.sha256), ("MD5", self.md5),
            ("Analyzed", self.analyzed_at.strftime("%Y-%m-%d %H:%M:%S UTC")),
            ("Tool", f"{APP_NAME} {APP_VERSION} (pymavlink {PYMAVLINK_VERSION})"),
            ("Time basis", self.time_basis)])
        if case:
            evidence["Case / exhibit"] = case
        if examiner:
            evidence["Examiner"] = examiner
        doc = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>Flight Log Report — {e(self.name)}</title>
<style>body{{font:13px/1.4 -apple-system,Segoe UI,Arial,sans-serif;margin:28px;color:#111}}h1{{font-size:20px;margin:0 0 4px}}
h2{{font-size:15px;border-bottom:2px solid #333;padding-bottom:3px;margin-top:26px}}table{{border-collapse:collapse;width:100%}}
th,td{{text-align:left;padding:3px 8px;border-bottom:1px solid #ddd;vertical-align:top}}th{{width:32%;color:#444;font-weight:600}}
.ev th{{width:auto;background:#f2f2f2}}td{{font-family:Consolas,Menlo,monospace;font-size:12px;word-break:break-all}}
tr.error td{{color:#b00020;font-weight:600}}tr.warn td{{color:#8a5a00}}.muted{{color:#666}}img{{max-width:100%;border:1px solid #ccc}}
@media print{{h2{{page-break-after:avoid}}tr{{page-break-inside:avoid}}}}</style></head><body>
<h1>Flight Log Forensic Report</h1><div class="muted">{e(APP_NAME)} {APP_VERSION} · generated {e(dt.datetime.now(dt.timezone.utc).strftime('%Y-%m-%d %H:%M:%S UTC'))}</div>
<h2>1. Evidence item</h2><table>{rows(evidence)}</table>
<h2>2. Aircraft &amp; firmware identifiers</h2><table>{rows(self.ident) or '<tr><td>None found</td></tr>'}</table>
<h2>3. Flight summary</h2><table>{rows(self.stats)}</table>
{'<h2>4. Flight path</h2><img src="data:image/png;base64,' + base64.b64encode(png).decode() + '">' if png else '<h2>4. Flight path</h2><p>No position data in this log.</p>'}
<h2>5. Flight modes</h2><table class="ev"><tr><th>UTC time</th><th>T+</th><th>Mode</th><th>Reason</th></tr>{mode_rows or '<tr><td colspan=4>None</td></tr>'}</table>
<h2>6. Timeline of events &amp; messages</h2><p class="muted">{e(self.time_basis)}</p>
<table class="ev"><tr><th>UTC time</th><th>T+</th><th>Type</th><th>Detail</th></tr>{ev_rows or '<tr><td colspan=4>None</td></tr>'}</table>
<h2>7. Message inventory</h2><table class="ev"><tr><th>Message type</th><th>Count</th></tr>{''.join(f'<tr><td>{e(k)}</td><td>{v:,}</td></tr>' for k, v in sorted(self.counts.items()))}</table>
</body></html>"""
        with open(out_path, "w", encoding="utf-8") as f:
            f.write(doc)
