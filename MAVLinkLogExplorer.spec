# PyInstaller build spec — produces a single-file Windows .exe or a macOS .app
# Build with:  pyinstaller --noconfirm MAVLinkLogExplorer.spec
import sys
from PyInstaller.utils.hooks import collect_all, copy_metadata

datas = [("assets/icon.png", "assets")] + copy_metadata("pymavlink")
binaries = []
hiddenimports = [
    "pymavlink.dialects.v20.ardupilotmega", "pymavlink.dialects.v20.common", "pymavlink.dialects.v20.minimal",
    "pymavlink.dialects.v10.ardupilotmega", "pymavlink.dialects.v10.common",
    "pymavlink.DFReader", "pymavlink.mavutil", "matplotlib.backends.backend_tkagg", "PIL._tkinter_finder", "truststore",
]
for pkg in ("tkinterdnd2", "tkintermapview", "sv_ttk"):
    d, b, h = collect_all(pkg)
    datas += d
    binaries += b
    hiddenimports += h

a = Analysis(
    ["app.py"],
    pathex=["."],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    excludes=["PyQt5", "PyQt6", "PySide2", "PySide6", "IPython", "pytest", "notebook", "scipy", "pandas"],
    noarchive=False,
)
pyz = PYZ(a.pure)

if sys.platform == "darwin":
    exe = EXE(pyz, a.scripts, [], exclude_binaries=True, name="MAVLink Log Explorer",
              console=False, icon="assets/icon.icns", argv_emulation=False)
    coll = COLLECT(exe, a.binaries, a.datas, name="MAVLink Log Explorer")
    app = BUNDLE(
        coll,
        name="MAVLink Log Explorer.app",
        icon="assets/icon.icns",
        bundle_identifier="com.dronetrace.mavlogexplorer",
        info_plist={
            "CFBundleShortVersionString": "1.0.0",
            "NSHighResolutionCapable": True,
            "CFBundleDocumentTypes": [{
                "CFBundleTypeName": "Flight log",
                "CFBundleTypeRole": "Viewer",
                "LSHandlerRank": "Alternate",
                "CFBundleTypeExtensions": ["bin", "BIN", "tlog", "log"],
            }],
        },
    )
else:
    exe = EXE(pyz, a.scripts, a.binaries, a.datas, [], name="MAVLink Log Explorer",
              console=False, icon="assets/icon.ico", upx=False)
