#!/bin/bash
# Builds "dist/MAVLink Log Explorer.app" and a zip for sharing.
# One-time requirement on the BUILD Mac only: Python 3.12 from https://www.python.org/downloads/macos/
# (Apple's built-in python3 ships an old Tk that doesn't work well.)
set -e
cd "$(dirname "$0")"
PY=""
for p in /Library/Frameworks/Python.framework/Versions/3.12/bin/python3 python3.12 python3; do
  if command -v "$p" >/dev/null 2>&1; then PY="$p"; break; fi
done
[ -z "$PY" ] && { echo "Install Python 3.12 from https://www.python.org/downloads/macos/ first."; exit 1; }
TK=$("$PY" -c "import tkinter; print(tkinter.TkVersion)" 2>/dev/null || echo 0)
if [ "$TK" != "8.6" ]; then
  echo "This Python ($PY) has Tk $TK. Install Python 3.12 from python.org (it includes Tk 8.6) and retry."; exit 1
fi
"$PY" -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt pyinstaller
pyinstaller --noconfirm MAVLinkLogExplorer.spec
cd dist
ditto -c -k --sequesterRsrc --keepParent "MAVLink Log Explorer.app" "MAVLink-Log-Explorer-mac-$(uname -m).zip"
echo
echo "Done! dist/MAVLink Log Explorer.app  (zip for sharing: dist/MAVLink-Log-Explorer-mac-$(uname -m).zip)"
open .
