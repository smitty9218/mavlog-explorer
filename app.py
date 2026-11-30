"""
MAVLink Log Explorer — a standalone GUI for examining drone flight logs with pymavlink.

Open (or drag in) an ArduPilot DataFlash log (.bin/.log) or a MAVLink telemetry log (.tlog)
to see identifiers, a map of the flight, a timeline of modes/events, parameters,
raw messages and plots — and export CSV / KML / GPX / a forensic report.
"""
from __future__ import annotations

import datetime as dt
import os
import platform
import queue
import subprocess
import sys
import threading
import tkinter as tk
import traceback
from tkinter import filedialog, messagebox, ttk

import mavlog_core as core

# ---- use the operating system's certificate store for HTTPS (map tiles) ------
# requests/urllib3 normally trust only certifi's bundle. On Windows machines behind an
# SSL-inspecting proxy or antivirus "web shield", that makes every tile download fail
# silently. truststore makes Python trust the same roots Windows/macOS already trust.
try:
    import truststore
    truststore.inject_into_ssl()
except Exception:
    pass

# ---- optional extras (the app still works without them) -------------------
try:
    from tkinterdnd2 import DND_FILES, TkinterDnD
    HAVE_DND = True
except Exception:
    HAVE_DND = False
try:
    import sv_ttk
except Exception:
    sv_ttk = None
try:
    import tkintermapview
except Exception:
    tkintermapview = None

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.dates as mdates  # noqa: E402
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

IS_MAC = platform.system() == "Darwin"
IS_WIN = platform.system() == "Windows"
LOG_TYPES = [("Flight logs", "*.bin *.BIN *.log *.LOG *.tlog *.TLOG"), ("DataFlash log", "*.bin *.BIN *.log"),
             ("Telemetry log", "*.tlog"), ("All files", "*.*")]
TILES = {
    "Satellite": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
    "Street map": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer/tile/{z}/{y}/{x}",
    "Topographic": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Topo_Map/MapServer/tile/{z}/{y}/{x}",
}
PRESETS = {
    "Altitude": [("CTUN", ["Alt"]), ("POS", ["RelHomeAlt"]), ("GLOBAL_POSITION_INT", ["relative_alt"]), ("VFR_HUD", ["alt"]), ("GPS", ["Alt"])],
    "Speed": [("GPS", ["Spd"]), ("VFR_HUD", ["groundspeed", "airspeed"])],
    "Battery": [("BAT", ["Volt", "Curr"]), ("SYS_STATUS", ["voltage_battery", "current_battery"])],
    "Attitude": [("ATT", ["Roll", "Pitch"]), ("ATTITUDE", ["roll", "pitch"])],
    "GPS sats": [("GPS", ["NSats", "HDop"]), ("GPS_RAW_INT", ["satellites_visible", "eph"])],
    "Vibration": [("VIBE", ["VibeX", "VibeY", "VibeZ"]), ("VIBRATION", ["vibration_x", "vibration_y", "vibration_z"])],
    "RC input": [("RCIN", ["C1", "C2", "C3", "C4"]), ("RC_CHANNELS", ["chan1_raw", "chan2_raw", "chan3_raw", "chan4_raw"])],
}
HELP_TEXT = f"""{core.APP_NAME} {core.APP_VERSION}

1. Open a log: drag a .bin, .log or .tlog file onto the window, or click "Open log…".
   The file is opened read-only; its SHA-256 and MD5 hashes are recorded.

2. Summary — evidence details, aircraft/firmware identifiers (board serial/UID,
   firmware version, system IDs, lifetime stats) and flight statistics.
   Double-click any row to copy its value.

3. Map — the flight path on satellite or street imagery (needs internet for the
   imagery). Drag the timeline slider or press ▶ to replay the flight.

4. Timeline — flight modes, arming, events, errors and autopilot messages in time
   order. Double-click a row to see where the aircraft was at that moment.

5. Parameters — every parameter stored in the log, searchable.

6. Messages — every message type recorded, with a preview and CSV export.

7. Plot — graph any value over time. Try the quick buttons (Altitude, Battery…).

Export menu: forensic report (open in a browser, print to PDF), Google Earth KML,
GPX, CSV of the track, timeline, parameters or any message type.

Times: DataFlash logs use the autopilot's GPS clock (UTC). Telemetry logs (.tlog)
use the ground station computer's clock.

Built on pymavlink {core.PYMAVLINK_VERSION} (LGPL-3.0, ArduPilot project).
"""


def open_path(path):
    try:
        if IS_WIN:
            os.startfile(path)  # type: ignore[attr-defined]
        elif IS_MAC:
            subprocess.Popen(["open", path])
        else:
            subprocess.Popen(["xdg-open", path])
    except Exception:
        pass


def reveal_path(path):
    try:
        if IS_WIN:
            subprocess.Popen(["explorer", "/select,", os.path.normpath(path)])
        elif IS_MAC:
            subprocess.Popen(["open", "-R", path])
        else:
            subprocess.Popen(["xdg-open", os.path.dirname(path)])
    except Exception:
        pass


def to_dt(ts):
    return dt.datetime.fromtimestamp(ts, dt.timezone.utc).replace(tzinfo=None)


class ScrolledTree(ttk.Frame):
    """Treeview with scrollbars."""

    def __init__(self, master, columns, headings=None, widths=None, show="headings", **kw):
        super().__init__(master)
        self.tree = ttk.Treeview(self, columns=columns, show=show, **kw)
        vs = ttk.Scrollbar(self, orient="vertical", command=self.tree.yview)
        hs = ttk.Scrollbar(self, orient="horizontal", command=self.tree.xview)
        self.tree.configure(yscrollcommand=vs.set, xscrollcommand=hs.set)
        self.tree.grid(row=0, column=0, sticky="nsew")
        vs.grid(row=0, column=1, sticky="ns")
        hs.grid(row=1, column=0, sticky="ew")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.set_columns(columns, headings, widths)

    def set_columns(self, columns, headings=None, widths=None):
        self.tree.configure(columns=columns)
        for i, c in enumerate(columns):
            self.tree.heading(c, text=(headings or columns)[i], anchor="w")
            w = (widths[i] if widths and i < len(widths) else 120)
            self.tree.column(c, width=w, minwidth=40, stretch=(widths is None or i == len(columns) - 1), anchor="w")

    def clear(self):
        self.tree.delete(*self.tree.get_children())


class App:
    def __init__(self, root: tk.Tk, initial_file=None):
        self.root = root
        self.a: core.LogAnalysis | None = None
        self.q: queue.Queue = queue.Queue()
        self.busy = False
        self.cancel_flag = False
        self.play_job = None
        self.map_marker = None
        self.tile_error = None
        self.track_idx_for_slider = []

        root.title(f"{core.APP_NAME}")
        root.geometry("1280x820")
        root.minsize(980, 640)
        if sv_ttk:
            sv_ttk.set_theme("light")
        self.style = ttk.Style()
        self.style.configure("Treeview", rowheight=24)
        self.style.configure("Big.TLabel", font=("TkDefaultFont", 20, "bold"))
        self.style.configure("Sub.TLabel", foreground="#666")
        self.style.configure("Section.TLabel", font=("TkDefaultFont", 11, "bold"))

        self._build_toolbar()
        self.body = ttk.Frame(root)
        self.body.pack(fill="both", expand=True)
        self._build_welcome()
        self._build_tabs()
        self._build_status()
        self.show_welcome(True)

        if HAVE_DND:
            for w in (root, self.welcome):
                try:
                    w.drop_target_register(DND_FILES)
                    w.dnd_bind("<<Drop>>", self._on_drop)
                except Exception:
                    pass
        root.bind_all("<Control-o>", lambda e: self.open_dialog())
        root.bind_all("<Command-o>" if IS_MAC else "<Control-O>", lambda e: self.open_dialog())
        self.root.after(100, self._poll)
        if initial_file:
            self.root.after(300, lambda: self.load(initial_file))

    # ------------------------------------------------------------------ UI
    def _build_toolbar(self):
        bar = ttk.Frame(self.root, padding=(10, 8))
        bar.pack(fill="x")
        ttk.Button(bar, text="📂  Open log…", style="Accent.TButton", command=self.open_dialog).pack(side="left")
        self.export_btn = ttk.Menubutton(bar, text="⤓  Export")
        m = tk.Menu(self.export_btn, tearoff=False)
        m.add_command(label="Forensic report (HTML / print to PDF)…", command=self.export_report)
        m.add_separator()
        m.add_command(label="Flight path → Google Earth (KML)…", command=lambda: self.export_simple("kml"))
        m.add_command(label="Flight path → GPX…", command=lambda: self.export_simple("gpx"))
        m.add_command(label="Flight path → CSV…", command=lambda: self.export_simple("track"))
        m.add_separator()
        m.add_command(label="Timeline / events → CSV…", command=lambda: self.export_simple("events"))
        m.add_command(label="Parameters → CSV…", command=lambda: self.export_simple("params"))
        m.add_command(label="All message types → CSV files in a folder…", command=self.export_all_csv)
        self.export_btn["menu"] = m
        self.export_btn.pack(side="left", padx=8)
        self.export_btn.state(["disabled"])
        ttk.Button(bar, text="?  Help", command=self.show_help).pack(side="right")
        self.theme_btn = ttk.Button(bar, text="🌙  Dark", command=self.toggle_theme)
        self.theme_btn.pack(side="right", padx=8)
        self.file_lbl = ttk.Label(bar, text="No log loaded", style="Sub.TLabel")
        self.file_lbl.pack(side="left", padx=12)

    def _build_welcome(self):
        self.welcome = ttk.Frame(self.body)
        inner = ttk.Frame(self.welcome, padding=40)
        inner.place(relx=0.5, rely=0.45, anchor="center")
        ttk.Label(inner, text="✈", font=("TkDefaultFont", 54)).pack()
        ttk.Label(inner, text=core.APP_NAME, style="Big.TLabel").pack(pady=(4, 2))
        ttk.Label(inner, text=("Drag a flight log onto this window" if HAVE_DND else "Open a flight log to begin"),
                  font=("TkDefaultFont", 13)).pack(pady=(10, 4))
        ttk.Label(inner, text="ArduPilot DataFlash logs (.bin, .log) and MAVLink telemetry logs (.tlog)",
                  style="Sub.TLabel").pack()
        ttk.Button(inner, text="📂  Open log…", style="Accent.TButton", command=self.open_dialog).pack(pady=18, ipadx=10, ipady=4)
        ttk.Label(inner, text="Files are opened read-only. SHA-256 and MD5 hashes are recorded for the report.",
                  style="Sub.TLabel").pack()

    def _build_status(self):
        bar = ttk.Frame(self.root, padding=(10, 4))
        bar.pack(fill="x", side="bottom")
        self.status = ttk.Label(bar, text="Ready")
        self.status.pack(side="left")
        self.prog = ttk.Progressbar(bar, length=240, mode="determinate", maximum=1.0)
        self.prog.pack(side="right")

    def _build_tabs(self):
        self.nb = ttk.Notebook(self.body)
        self.tab_sum = ttk.Frame(self.nb, padding=8)
        self.tab_map = ttk.Frame(self.nb, padding=8)
        self.tab_tl = ttk.Frame(self.nb, padding=8)
        self.tab_par = ttk.Frame(self.nb, padding=8)
        self.tab_msg = ttk.Frame(self.nb, padding=8)
        self.tab_plot = ttk.Frame(self.nb, padding=8)
        self._map_needs_fit = False
        self.nb.bind("<<NotebookTabChanged>>", self._on_tab)
        for t, n in [(self.tab_sum, "  Summary  "), (self.tab_map, "  Map  "), (self.tab_tl, "  Timeline  "),
                     (self.tab_par, "  Parameters  "), (self.tab_msg, "  Messages  "), (self.tab_plot, "  Plot  ")]:
            self.nb.add(t, text=n)
        self._build_summary()
        self._build_map()
        self._build_timeline()
        self._build_params()
        self._build_messages()
        self._build_plot()

    def _on_tab(self, _e=None):
        if self.nb.select() == str(self.tab_map) and self._map_needs_fit:
            self.root.after(120, self.fit_map)

    def show_welcome(self, on):
        if on:
            self.nb.pack_forget()
            self.welcome.pack(fill="both", expand=True)
        else:
            self.welcome.pack_forget()
            self.nb.pack(fill="both", expand=True, padx=8, pady=(0, 4))

    # Summary ---------------------------------------------------------------
    def _build_summary(self):
        top = ttk.Frame(self.tab_sum)
        top.pack(fill="x", pady=(0, 6))
        self.basis_lbl = ttk.Label(top, text="", style="Sub.TLabel", wraplength=1100)
        self.basis_lbl.pack(side="left")
        ttk.Label(top, text="Double-click a row to copy its value", style="Sub.TLabel").pack(side="right")
        self.sum = ScrolledTree(self.tab_sum, ["value"], ["Value"], [700], show="tree headings")
        self.sum.tree.heading("#0", text="Item", anchor="w")
        self.sum.tree.column("#0", width=330, stretch=False)
        self.sum.pack(fill="both", expand=True)
        self.sum.tree.tag_configure("section", font=("TkDefaultFont", 11, "bold"))
        self.sum.tree.bind("<Double-1>", self._copy_summary)

    def _copy_summary(self, _e=None):
        sel = self.sum.tree.selection()
        if not sel:
            return
        vals = self.sum.tree.item(sel[0], "values")
        if vals:
            self.copy(vals[0])

    def fill_summary(self):
        a = self.a
        t = self.sum.tree
        self.sum.clear()
        self.basis_lbl.configure(text="⏱  " + a.time_basis)

        def section(title, items):
            pid = t.insert("", "end", text=title, open=True, tags=("section",))
            for k, v in items:
                t.insert(pid, "end", text=k, values=(v,))
        section("Evidence item", [
            ("File name", a.name), ("Full path", a.path), ("File size", f"{a.size:,} bytes"), ("Log format", a.kind),
            ("SHA-256", a.sha256), ("MD5", a.md5), ("Analyzed", a.analyzed_at.strftime("%Y-%m-%d %H:%M:%S UTC")),
            ("Tool", f"{core.APP_NAME} {core.APP_VERSION} · pymavlink {core.PYMAVLINK_VERSION}")])
        section("Aircraft & firmware identifiers", list(a.ident.items()) or [("(none found)", "")])
        section("Flight summary", list(a.stats.items()))
        if a.errors:
            section("Read problems", [(f"#{i+1}", e) for i, e in enumerate(a.errors)])

    # Map -------------------------------------------------------------------
    def _build_map(self):
        ctl = ttk.Frame(self.tab_map)
        ctl.pack(fill="x", pady=(0, 6))
        ttk.Label(ctl, text="Imagery:").pack(side="left")
        self.tile_var = tk.StringVar(value="Satellite")
        cb = ttk.Combobox(ctl, textvariable=self.tile_var, values=list(TILES), state="readonly", width=14)
        cb.pack(side="left", padx=(4, 12))
        cb.bind("<<ComboboxSelected>>", lambda e: self.set_tiles())
        ttk.Button(ctl, text="Fit flight", command=self.fit_map).pack(side="left")
        self.show_modes_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(ctl, text="Show mode changes", variable=self.show_modes_var, command=self.draw_map).pack(side="left", padx=12)
        self.map_info = ttk.Label(ctl, text="", style="Sub.TLabel")
        self.map_info.pack(side="right")

        if tkintermapview:
            self.map = tkintermapview.TkinterMapView(self.tab_map, corner_radius=0)
            self.map.pack(fill="both", expand=True)
            self.set_tiles()
        else:
            self.map = None
            ttk.Label(self.tab_map, text="Map component not available.").pack(expand=True)

        tl = ttk.Frame(self.tab_map, padding=(0, 6, 0, 0))
        tl.pack(fill="x")
        self.play_btn = ttk.Button(tl, text="▶", width=3, command=self.toggle_play)
        self.play_btn.pack(side="left")
        self.speed_var = tk.StringVar(value="10×")
        ttk.Combobox(tl, textvariable=self.speed_var, values=["1×", "5×", "10×", "30×", "60×"], width=5, state="readonly").pack(side="left", padx=6)
        self.slider = ttk.Scale(tl, from_=0, to=1, orient="horizontal", command=self._on_slider)
        self.slider.pack(side="left", fill="x", expand=True, padx=6)
        self.pos_lbl = ttk.Label(self.tab_map, text="", font=("TkFixedFont", 10))
        self.pos_lbl.pack(fill="x", pady=(4, 0))

    def set_tiles(self):
        if self.map:
            self.map.set_tile_server(TILES[self.tile_var.get()], max_zoom=19)
            self.probe_tiles()

    def probe_tiles(self):
        """tkintermapview swallows every download error and just shows grey tiles.
        Fetch one tile ourselves so a network/SSL/proxy problem is reported, not hidden."""
        import requests
        url = TILES[self.tile_var.get()].replace("{z}", "1").replace("{y}", "0").replace("{x}", "0")
        ua = getattr(self.map, "user_agent", "MAVLinkLogExplorer")

        def run():
            try:
                r = requests.get(url, timeout=10, headers={"User-Agent": ua})
                r.raise_for_status()
                if not r.headers.get("Content-Type", "").startswith("image"):
                    raise ValueError(f"server returned {r.headers.get('Content-Type', 'no content type')}, not an image")
                err = None
            except Exception as e:  # noqa: BLE001
                msg = str(e)
                if "Caused by " in msg:  # requests buries the real reason (SSL, proxy, DNS) at the end
                    msg = msg[msg.rfind("Caused by ") + 10:]
                err = f"{type(e).__name__}: {msg[:200]}"
            self.q.put(("mapinfo", err))
        threading.Thread(target=run, daemon=True).start()

    def _show_tile_status(self):
        if self.tile_error:
            self.map_info.configure(text=f"Map imagery not loading ({self.tile_error}). Track and markers are still correct.")

    def draw_map(self):
        if not self.map or not self.a:
            return
        a = self.a
        self.map.delete_all_path()
        self.map.delete_all_marker()
        self.map_marker = None
        if not a.track:
            self.map_info.configure(text="No position data in this log")
            self.pos_lbl.configure(text="")
            return
        step = max(1, len(a.track) // 3000)
        pts = [(p[1], p[2]) for p in a.track[::step]]
        if pts[-1] != (a.track[-1][1], a.track[-1][2]):
            pts.append((a.track[-1][1], a.track[-1][2]))
        if len(pts) >= 2:
            self.map.set_path(pts, color="#ff2d2d", width=3)
        if a.home:
            self.map.set_marker(a.home[0], a.home[1], text="Home", marker_color_circle="white", marker_color_outside="#1a9c3b")
        to, ld = a.takeoff_landing()
        if ld:
            self.map.set_marker(ld[1], ld[2], text="Landing / last", marker_color_circle="white", marker_color_outside="#1f5fd1")
        if self.show_modes_var.get():
            for t, m, _ in a.modes:
                p = a.point_at(t)
                if p:
                    self.map.set_marker(p[1], p[2], text=m, marker_color_circle="#ffd400", marker_color_outside="#7a5c00",
                                        text_color="#222", font=("TkDefaultFont", 9, "bold"))
        self.map_marker = self.map.set_marker(a.track[0][1], a.track[0][2], text="", marker_color_circle="#ffffff",
                                              marker_color_outside="#ff2d2d")
        self.slider.configure(from_=0, to=len(a.track) - 1)
        self.slider.set(0)
        self._on_slider(0)
        self.map_info.configure(text=f"{len(a.track):,} positions from {a.track_source} · imagery © Esri")
        self._show_tile_status()
        self._map_needs_fit = True
        if self.nb.select() == str(self.tab_map):
            self.root.after(150, self.fit_map)

    def fit_map(self):
        if not self.map or not self.a or not self.a.track:
            return
        if self.map.winfo_width() < 50:
            self.root.after(150, self.fit_map)
            return
        self._map_needs_fit = False
        lats = [p[1] for p in self.a.track]
        lons = [p[2] for p in self.a.track]
        if max(lats) - min(lats) < 1e-5 and max(lons) - min(lons) < 1e-5:
            self.map.set_position(lats[0], lons[0])
            self.map.set_zoom(18)
            return
        pad_la = (max(lats) - min(lats)) * 0.15 + 0.0003
        pad_lo = (max(lons) - min(lons)) * 0.15 + 0.0003
        self.map.fit_bounding_box((max(lats) + pad_la, min(lons) - pad_lo), (min(lats) - pad_la, max(lons) + pad_lo))

    def _on_slider(self, val):
        if not self.a or not self.a.track:
            return
        i = max(0, min(len(self.a.track) - 1, int(float(val))))
        t, la, lo, alt, rel, spd = self.a.track[i]
        if self.map_marker:
            self.map_marker.set_position(la, lo)
        rel_s = f"{rel:7.1f} m AGL" if rel is not None else ""
        spd_s = f"{spd:5.1f} m/s" if spd is not None else ""
        self.pos_lbl.configure(text=f"{core.fmt_time(t, True)}   T+ {self.a.t_plus(t):>9}   {la:.7f}, {lo:.7f}   "
                                    f"{rel_s}   {spd_s}   mode: {self.a.mode_at(t)}")

    def seek_time(self, ts):
        if not self.a or not self.a.track or ts is None:
            return
        tr = self.a.track
        lo, hi = 0, len(tr) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if tr[mid][0] < ts:
                lo = mid + 1
            else:
                hi = mid
        self.slider.set(lo)
        self._on_slider(lo)
        if self.map:
            self.map.set_position(tr[lo][1], tr[lo][2])

    def toggle_play(self):
        if self.play_job:
            self.root.after_cancel(self.play_job)
            self.play_job = None
            self.play_btn.configure(text="▶")
            return
        if not self.a or not self.a.track:
            return
        self.play_btn.configure(text="⏸")
        self._play_step()

    def _play_step(self):
        tr = self.a.track
        i = int(float(self.slider.get()))
        if i >= len(tr) - 1:
            self.toggle_play()
            return
        speed = float(self.speed_var.get().rstrip("×"))
        target = tr[i][0] + 0.1 * speed
        j = i + 1
        while j < len(tr) - 1 and tr[j][0] < target:
            j += 1
        self.slider.set(j)
        self._on_slider(j)
        self.play_job = self.root.after(100, self._play_step)

    # Timeline ----------------------------------------------------------------
    def _build_timeline(self):
        f = ttk.Frame(self.tab_tl)
        f.pack(fill="x", pady=(0, 6))
        self.tl_filters = {}
        for key, label in [("MODE", "Flight modes"), ("ARM", "Arm / disarm"), ("EVENT", "Events"), ("ERROR", "Errors"),
                           ("TEXT", "Autopilot messages"), ("PARAM", "Param changes")]:
            v = tk.BooleanVar(value=True)
            self.tl_filters[key] = v
            ttk.Checkbutton(f, text=label, variable=v, command=self.fill_timeline).pack(side="left", padx=(0, 10))
        self.tl_search = tk.StringVar()
        e = ttk.Entry(f, textvariable=self.tl_search, width=28)
        e.pack(side="right")
        ttk.Label(f, text="Search:").pack(side="right", padx=4)
        self.tl_search.trace_add("write", lambda *a: self.fill_timeline())
        ttk.Label(self.tab_tl, text="Double-click a row to show that moment on the map.", style="Sub.TLabel").pack(anchor="w", pady=(0, 4))
        self.tl = ScrolledTree(self.tab_tl, ["utc", "tplus", "type", "detail"], ["UTC time", "T+", "Type", "Detail"],
                               [230, 90, 110, 700])
        self.tl.pack(fill="both", expand=True)
        self.tl.tree.tag_configure("error", foreground="#c62828")
        self.tl.tree.tag_configure("warn", foreground="#a15c00")
        self.tl.tree.tag_configure("mode", foreground="#1f5fd1")
        self.tl.tree.bind("<Double-1>", self._tl_dbl)

    def _kind_group(self, kind):
        if kind in ("MODE", "ARM", "EVENT", "ERROR", "PARAM"):
            return kind
        return "TEXT"

    def fill_timeline(self):
        if not self.a:
            return
        self.tl.clear()
        q = self.tl_search.get().strip().lower()
        self._tl_times = {}
        for e in self.a.events:
            if not self.tl_filters[self._kind_group(e["kind"])].get():
                continue
            if q and q not in e["text"].lower() and q not in e["kind"].lower():
                continue
            tag = "mode" if e["kind"] == "MODE" else e["level"]
            iid = self.tl.tree.insert("", "end", values=(core.fmt_time(e["t"], True), self.a.t_plus(e["t"]), e["kind"], e["text"]), tags=(tag,))
            self._tl_times[iid] = e["t"]

    def _tl_dbl(self, _e):
        sel = self.tl.tree.selection()
        if sel and self.a and self.a.track:
            self.nb.select(self.tab_map)
            self.root.after(50, lambda: self.seek_time(self._tl_times.get(sel[0])))

    # Params ------------------------------------------------------------------
    def _build_params(self):
        f = ttk.Frame(self.tab_par)
        f.pack(fill="x", pady=(0, 6))
        ttk.Label(f, text="Search:").pack(side="left")
        self.par_search = tk.StringVar()
        ttk.Entry(f, textvariable=self.par_search, width=30).pack(side="left", padx=6)
        self.par_search.trace_add("write", lambda *a: self.fill_params())
        ttk.Button(f, text="Export parameters to CSV…", command=lambda: self.export_simple("params")).pack(side="right")
        self.par_count = ttk.Label(f, text="", style="Sub.TLabel")
        self.par_count.pack(side="left", padx=10)
        self.par = ScrolledTree(self.tab_par, ["name", "value", "note"], ["Name", "Value", "Note"], [280, 160, 400])
        self.par.pack(fill="both", expand=True)
        self.par.tree.tag_configure("id", foreground="#1f5fd1")
        self.par.tree.tag_configure("chg", foreground="#a15c00")
        self.par.tree.bind("<Double-1>", lambda e: self._copy_row(self.par.tree, 1))

    def fill_params(self):
        if not self.a:
            return
        self.par.clear()
        q = self.par_search.get().strip().upper()
        changed = {n for _, n, _, _ in self.a.param_changes}
        n = 0
        for k in sorted(self.a.params):
            if q and q not in k.upper():
                continue
            note, tag = "", ()
            if k in changed:
                note, tag = "changed during log (see Timeline)", ("chg",)
            elif k in core.ID_PARAMS:
                note, tag = "identifying / history parameter", ("id",)
            self.par.tree.insert("", "end", values=(k, f"{self.a.params[k]:.7g}", note), tags=tag)
            n += 1
        self.par_count.configure(text=f"{n:,} of {len(self.a.params):,} parameters")

    # Messages ----------------------------------------------------------------
    def _build_messages(self):
        pw = ttk.PanedWindow(self.tab_msg, orient="horizontal")
        pw.pack(fill="both", expand=True)
        left = ttk.Frame(pw)
        right = ttk.Frame(pw)
        pw.add(left, weight=1)
        pw.add(right, weight=4)
        self.msg_types = ScrolledTree(left, ["type", "count"], ["Message type", "Count"], [150, 80])
        self.msg_types.pack(fill="both", expand=True)
        self.msg_types.tree.bind("<<TreeviewSelect>>", self._on_msg_type)
        top = ttk.Frame(right)
        top.pack(fill="x", pady=(0, 6), padx=(8, 0))
        self.msg_info = ttk.Label(top, text="Select a message type on the left.", style="Sub.TLabel")
        self.msg_info.pack(side="left")
        self.msg_export_btn = ttk.Button(top, text="Export this type to CSV…", command=self.export_selected_type)
        self.msg_export_btn.pack(side="right")
        self.msg_plot_btn = ttk.Button(top, text="Plot…", command=self._plot_selected_type)
        self.msg_plot_btn.pack(side="right", padx=6)
        self.msg_rows = ScrolledTree(right, ["-"], ["-"])
        self.msg_rows.pack(fill="both", expand=True, padx=(8, 0))

    def fill_msg_types(self):
        self.msg_types.clear()
        for k, v in sorted(self.a.counts.items()):
            self.msg_types.tree.insert("", "end", iid=k, values=(k, f"{v:,}"))

    def _selected_type(self):
        sel = self.msg_types.tree.selection()
        return sel[0] if sel else None

    def _on_msg_type(self, _e=None):
        mtype = self._selected_type()
        if not mtype or self.busy:
            return
        cols = self.a.columns_for(mtype)
        self.msg_rows.clear()
        self.msg_rows.set_columns(cols, cols, [220, 80] + [110] * (len(cols) - 2))
        limit = 2000
        self.msg_info.configure(text=f"Loading {mtype}…")

        def work():
            return [self.a.row_for(m, cols) for m in self.a.iter_messages(mtype, limit=limit)]

        def done(rows):
            if self._selected_type() != mtype:
                return
            for r in rows:
                self.msg_rows.tree.insert("", "end", values=r)
            total = self.a.counts.get(mtype, 0)
            more = f" (showing first {limit:,} — export to CSV for all)" if total > limit else ""
            self.msg_info.configure(text=f"{mtype}: {total:,} messages{more}")
        self.run_bg(work, done, f"Loading {mtype}…", quiet=True)

    def _plot_selected_type(self):
        mtype = self._selected_type()
        if mtype:
            self.nb.select(self.tab_plot)
            self.plot_type.set(mtype)
            self._on_plot_type()

    # Plot ------------------------------------------------------------------
    def _build_plot(self):
        left = ttk.Frame(self.tab_plot, width=250)
        left.pack(side="left", fill="y", padx=(0, 8))
        ttk.Label(left, text="Quick plots", style="Section.TLabel").pack(anchor="w")
        qp = ttk.Frame(left)
        qp.pack(fill="x", pady=4)
        for i, name in enumerate(PRESETS):
            ttk.Button(qp, text=name, command=lambda n=name: self.plot_preset(n)).grid(row=i // 2, column=i % 2, sticky="ew", padx=2, pady=2)
        qp.columnconfigure(0, weight=1)
        qp.columnconfigure(1, weight=1)
        ttk.Separator(left).pack(fill="x", pady=8)
        ttk.Label(left, text="Custom plot", style="Section.TLabel").pack(anchor="w")
        ttk.Label(left, text="Message type:").pack(anchor="w", pady=(6, 0))
        self.plot_type = tk.StringVar()
        self.plot_type_cb = ttk.Combobox(left, textvariable=self.plot_type, state="readonly", width=26)
        self.plot_type_cb.pack(fill="x")
        self.plot_type_cb.bind("<<ComboboxSelected>>", lambda e: self._on_plot_type())
        ttk.Label(left, text="Fields (Ctrl/⌘-click for several):").pack(anchor="w", pady=(8, 0))
        lf = ttk.Frame(left)
        lf.pack(fill="both", expand=True)
        self.plot_fields = tk.Listbox(lf, selectmode="extended", height=14, exportselection=False)
        sb = ttk.Scrollbar(lf, command=self.plot_fields.yview)
        self.plot_fields.configure(yscrollcommand=sb.set)
        self.plot_fields.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        self.plot_fields.bind("<Double-1>", lambda e: self.plot_custom())
        ttk.Button(left, text="Plot selected", style="Accent.TButton", command=self.plot_custom).pack(fill="x", pady=8)
        self.plot_modes_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(left, text="Mark flight-mode changes", variable=self.plot_modes_var).pack(anchor="w")

        right = ttk.Frame(self.tab_plot)
        right.pack(side="left", fill="both", expand=True)
        self.fig = Figure(figsize=(8, 5), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        tb = NavigationToolbar2Tk(self.canvas, right, pack_toolbar=False)
        tb.update()
        tb.pack(side="bottom", fill="x")
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        self._plot_message("Choose a quick plot or pick a message type and fields.")

    def _plot_message(self, text):
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        ax.axis("off")
        ax.text(0.5, 0.5, text, ha="center", va="center", fontsize=12, color="#666", wrap=True)
        self.canvas.draw_idle()

    def _numeric_fields(self, mtype):
        skip = {"TimeUS", "TimeMS", "time_boot_ms", "time_usec", "Name", "Message", "text", "param_id", "Format", "Columns"}
        return [f for f in self.a.fields.get(mtype, []) if f not in skip]

    def _on_plot_type(self):
        self.plot_fields.delete(0, "end")
        for f in self._numeric_fields(self.plot_type.get()):
            self.plot_fields.insert("end", f)

    def plot_preset(self, name):
        if not self.a:
            return
        for mtype, fields in PRESETS[name]:
            if self.a.counts.get(mtype):
                fl = [f for f in fields if f in self.a.fields.get(mtype, [])]
                if fl:
                    self.plot_type.set(mtype)
                    self._on_plot_type()
                    self.do_plot(mtype, fl, title=name)
                    return
        self._plot_message(f"No {name.lower()} data in this log.")

    def plot_custom(self):
        mtype = self.plot_type.get()
        fields = [self.plot_fields.get(i) for i in self.plot_fields.curselection()]
        if not mtype or not fields:
            messagebox.showinfo(core.APP_NAME, "Pick a message type and at least one field.")
            return
        self.do_plot(mtype, fields[:6])

    def do_plot(self, mtype, fields, title=None):
        a = self.a

        def work():
            data = {f: ([], []) for f in fields}
            for m in a.iter_messages(mtype):
                ts = getattr(m, "_timestamp", None)
                if ts is None:
                    continue
                inst = getattr(m, "I", getattr(m, "Inst", getattr(m, "Instance", 0)))
                if mtype in ("GPS", "BAT", "BARO", "IMU", "MAG") and inst not in (0, None):
                    continue
                for f in fields:
                    v = getattr(m, f, None)
                    if isinstance(v, (int, float)):
                        data[f][0].append(to_dt(ts))
                        data[f][1].append(v * core.SCALE.get((mtype, f), (1, ""))[0])
            return data

        def done(data):
            self.fig.clear()
            ax = self.fig.add_subplot(111)
            any_data = False
            for f, (xs, ys) in data.items():
                if xs:
                    unit = core.SCALE.get((mtype, f), (1, ""))[1]
                    ax.plot(xs, ys, lw=1.2, label=f + (f" ({unit})" if unit else ""))
                    any_data = True
            if not any_data:
                self._plot_message(f"No numeric data for {mtype}.{', '.join(fields)}")
                return
            if self.plot_modes_var.get():
                lo, hi = ax.get_xlim()
                for t, m, _ in a.modes:
                    x = to_dt(t)
                    if lo <= mdates.date2num(x) <= hi:
                        ax.axvline(x, color="#999", ls="--", lw=0.8)
                        ax.text(x, 1.0, " " + m, transform=ax.get_xaxis_transform(), rotation=90, va="top", ha="left",
                                fontsize=7, color="#555")
            for a0, a1 in a.arm_periods:
                if a0 and a1:
                    ax.axvspan(to_dt(a0), to_dt(a1), color="#ffcc00", alpha=0.08, lw=0)
            ax.set_title(f"{title + ' — ' if title else ''}{mtype}: {', '.join(fields)}", fontsize=11)
            ax.set_xlabel("UTC time" + ("" if a.kind.startswith("DataFlash") else " (ground station clock)"))
            ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M:%S"))
            ax.grid(alpha=0.3)
            ax.legend(loc="upper right", fontsize=8)
            self.fig.autofmt_xdate()
            self.fig.tight_layout()
            self.canvas.draw_idle()
        self.run_bg(work, done, f"Plotting {mtype}…")

    # ------------------------------------------------------------------ actions
    def open_dialog(self):
        if self.busy:
            return
        p = filedialog.askopenfilename(title="Open flight log", filetypes=LOG_TYPES)
        if p:
            self.load(p)

    def _on_drop(self, event):
        files = self.root.tk.splitlist(event.data)
        if files:
            self.load(files[0])
        return event.action

    def load(self, path):
        if self.busy:
            return
        if not os.path.isfile(path):
            messagebox.showerror(core.APP_NAME, f"Not a file:\n{path}")
            return
        if self.play_job:
            self.toggle_play()
        an = core.LogAnalysis(path)

        def work():
            return an.run(progress=lambda stage, f: self.q.put(("progress", stage, f)), cancel=lambda: self.cancel_flag)

        def done(a):
            self.a = a
            self.file_lbl.configure(text=f"{a.name}  ·  {a.kind}  ·  {a.size / 1e6:.1f} MB")
            self.root.title(f"{a.name} — {core.APP_NAME}")
            self.show_welcome(False)
            self.export_btn.state(["!disabled"])
            self.fill_summary()
            self.fill_timeline()
            self.fill_params()
            self.fill_msg_types()
            self.plot_type_cb.configure(values=sorted(t for t in a.counts if self._numeric_fields(t)))
            self.msg_rows.clear()
            self.nb.select(self.tab_sum)
            self.draw_map()
            self._plot_message("Choose a quick plot or pick a message type and fields.")
            n_err = sum(1 for e in a.events if e["level"] == "error")
            self.set_status(f"Loaded {a.name}: {sum(a.counts.values()):,} messages, {len(a.track):,} positions, "
                            f"{len(a.modes)} mode changes, {n_err} errors/warnings flagged.")
        self.run_bg(work, done, f"Opening {os.path.basename(path)}…")

    def copy(self, text):
        self.root.clipboard_clear()
        self.root.clipboard_append(str(text))
        self.set_status(f"Copied: {str(text)[:80]}")

    def _copy_row(self, tree, col):
        sel = tree.selection()
        if sel:
            self.copy(tree.item(sel[0], "values")[col])

    def ask_save(self, title, default, ext, types):
        return filedialog.asksaveasfilename(title=title, initialfile=default, defaultextension=ext, filetypes=types)

    def _base(self):
        return os.path.splitext(self.a.name)[0] if self.a else "log"

    def export_simple(self, what):
        if not self.a:
            return
        a, b = self.a, self._base()
        spec = {
            "kml": ("Save Google Earth file", f"{b}_flight.kml", ".kml", [("KML", "*.kml")], a.export_kml, True),
            "gpx": ("Save GPX track", f"{b}_flight.gpx", ".gpx", [("GPX", "*.gpx")], a.export_gpx, True),
            "track": ("Save flight path CSV", f"{b}_track.csv", ".csv", [("CSV", "*.csv")], a.export_track_csv, True),
            "events": ("Save timeline CSV", f"{b}_timeline.csv", ".csv", [("CSV", "*.csv")], a.export_events_csv, False),
            "params": ("Save parameters CSV", f"{b}_parameters.csv", ".csv", [("CSV", "*.csv")], a.export_params_csv, False),
        }[what]
        title, default, ext, types, fn, needs_track = spec
        if needs_track and not a.track:
            messagebox.showinfo(core.APP_NAME, "This log has no position data to export.")
            return
        p = self.ask_save(title, default, ext, types)
        if p:
            self.run_bg(lambda: fn(p), lambda _r: self._exported(p), "Exporting…")

    def export_selected_type(self):
        mtype = self._selected_type()
        if not mtype or not self.a:
            messagebox.showinfo(core.APP_NAME, "Select a message type first.")
            return
        p = self.ask_save(f"Export {mtype}", f"{self._base()}_{mtype}.csv", ".csv", [("CSV", "*.csv")])
        if p:
            self.run_bg(lambda: self.a.export_csv(mtype, p, cancel=lambda: self.cancel_flag),
                        lambda n: self._exported(p, f"{n:,} rows"), f"Exporting {mtype}…")

    def export_all_csv(self):
        if not self.a:
            return
        d = filedialog.askdirectory(title="Choose a folder for the CSV files")
        if not d:
            return
        out = os.path.join(d, f"{self._base()}_csv")
        os.makedirs(out, exist_ok=True)
        types = [t for t in sorted(self.a.counts) if t not in ("BAD_DATA", "FMT", "FMTU", "UNIT", "MULT")]

        def work():
            for i, t in enumerate(types):
                self.q.put(("progress", f"Exporting {t} ({i + 1}/{len(types)})…", (i + 1) / len(types)))
                self.a.export_csv(t, os.path.join(out, f"{t}.csv"), cancel=lambda: self.cancel_flag)
            return len(types)
        self.run_bg(work, lambda n: self._exported(out, f"{n} CSV files", folder=True), "Exporting all message types…")

    def export_report(self):
        if not self.a:
            return
        dlg = tk.Toplevel(self.root)
        dlg.title("Forensic report")
        dlg.transient(self.root)
        dlg.resizable(False, False)
        frm = ttk.Frame(dlg, padding=16)
        frm.pack(fill="both")
        ttk.Label(frm, text="Optional details to include in the report:").grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 8))
        case_v, exam_v = tk.StringVar(), tk.StringVar()
        ttk.Label(frm, text="Case / exhibit #").grid(row=1, column=0, sticky="w")
        ttk.Entry(frm, textvariable=case_v, width=36).grid(row=1, column=1, pady=3)
        ttk.Label(frm, text="Examiner").grid(row=2, column=0, sticky="w")
        ttk.Entry(frm, textvariable=exam_v, width=36).grid(row=2, column=1, pady=3)
        res = {}

        def ok():
            res["ok"] = True
            dlg.destroy()
        bf = ttk.Frame(frm)
        bf.grid(row=3, column=0, columnspan=2, sticky="e", pady=(12, 0))
        ttk.Button(bf, text="Cancel", command=dlg.destroy).pack(side="right")
        ttk.Button(bf, text="Save report…", style="Accent.TButton", command=ok).pack(side="right", padx=6)
        dlg.grab_set()
        self.root.wait_window(dlg)
        if not res:
            return
        p = self.ask_save("Save forensic report", f"{self._base()}_report.html", ".html", [("HTML report", "*.html")])
        if p:
            self.run_bg(lambda: self.a.export_report(p, examiner=exam_v.get(), case=case_v.get()),
                        lambda _r: (self._exported(p), open_path(p)), "Writing report…")

    def _exported(self, path, extra="", folder=False):
        self.set_status(f"Saved {path}" + (f" ({extra})" if extra else ""))
        if messagebox.askyesno(core.APP_NAME, f"Saved{(' ' + extra) if extra else ''}:\n{path}\n\nShow it in the folder?"):
            open_path(path) if folder else reveal_path(path)

    def toggle_theme(self):
        if not sv_ttk:
            return
        dark = sv_ttk.get_theme() == "light"
        sv_ttk.set_theme("dark" if dark else "light")
        self.theme_btn.configure(text="☀  Light" if dark else "🌙  Dark")
        self.style.configure("Treeview", rowheight=24)

    def show_help(self):
        w = tk.Toplevel(self.root)
        w.title("How to use")
        w.transient(self.root)
        txt = tk.Text(w, width=86, height=34, wrap="word", padx=14, pady=12, relief="flat")
        txt.insert("1.0", HELP_TEXT)
        txt.configure(state="disabled")
        txt.pack(fill="both", expand=True)
        ttk.Button(w, text="Close", command=w.destroy).pack(pady=8)

    # ------------------------------------------------------------------ background work
    def set_status(self, text):
        self.status.configure(text=text)

    def run_bg(self, work, done, label, quiet=False):
        if self.busy:
            return
        self.busy = True
        self.cancel_flag = False
        self.set_status(label)
        self.prog.configure(mode="indeterminate")
        self.prog.start(12)
        self.root.configure(cursor="watch")

        def runner():
            try:
                self.q.put(("done", done, work()))
            except Exception as e:  # noqa: BLE001
                self.q.put(("error", e, traceback.format_exc()))
        threading.Thread(target=runner, daemon=True).start()

    def _poll(self):
        try:
            while True:
                item = self.q.get_nowait()
                kind = item[0]
                if kind == "mapinfo":
                    self.tile_error = item[1]
                    if self.tile_error:
                        print(f"Map tile check failed: {self.tile_error}", file=sys.stderr)
                    self._show_tile_status()
                    continue
                if kind == "progress":
                    _, stage, frac = item
                    if str(self.prog.cget("mode")) != "determinate":
                        self.prog.stop()
                        self.prog.configure(mode="determinate")
                    self.prog["value"] = frac
                    self.set_status(stage)
                elif kind in ("done", "error"):
                    self.busy = False
                    self.prog.stop()
                    self.prog.configure(mode="determinate")
                    self.prog["value"] = 0
                    self.root.configure(cursor="")
                    if kind == "done":
                        self.set_status("Ready")
                        try:
                            item[1](item[2])
                        except Exception as e:  # noqa: BLE001
                            traceback.print_exc()
                            messagebox.showerror(core.APP_NAME, f"Something went wrong:\n{e}")
                    else:
                        self.set_status("Error")
                        print(item[2], file=sys.stderr)
                        messagebox.showerror(core.APP_NAME, f"Could not complete the operation:\n\n{item[1]}\n\n"
                                                            "Is this a valid ArduPilot .bin/.log or MAVLink .tlog file?")
        except queue.Empty:
            pass
        self.root.after(80, self._poll)


def main():
    if IS_WIN:
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = TkinterDnD.Tk() if HAVE_DND else tk.Tk()
    try:
        here = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
        icon = os.path.join(here, "assets", "icon.png")
        if os.path.exists(icon):
            root.iconphoto(True, tk.PhotoImage(file=icon))
    except Exception:
        pass
    initial = next((a for a in sys.argv[1:] if os.path.isfile(a)), None)
    app = App(root, initial)
    if IS_MAC:  # files dropped on the Dock icon / "Open With" in Finder
        try:
            root.createcommand("::tk::mac::OpenDocument", lambda *p: app.load(p[0]) if p else None)
        except Exception:
            pass
    root.mainloop()


if __name__ == "__main__":
    main()
