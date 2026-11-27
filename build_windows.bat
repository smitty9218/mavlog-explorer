@echo off
REM Builds "dist\MAVLink Log Explorer.exe" (single file, no Python needed to run it).
REM One-time requirement on the BUILD computer only: Python 3.12 from https://www.python.org/downloads/
cd /d "%~dp0"
where py >nul 2>nul
if errorlevel 1 (
  echo Python is not installed. Install Python 3.12 from https://www.python.org/downloads/ ^(tick "Add to PATH"^) and run this again.
  pause
  exit /b 1
)
py -3.12 -m venv .venv 2>nul || py -3 -m venv .venv
call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
pip install -r requirements.txt pyinstaller
pyinstaller --noconfirm MAVLinkLogExplorer.spec
if exist "dist\MAVLink Log Explorer.exe" (
  echo.
  echo Done!  dist\MAVLink Log Explorer.exe  -- copy this file to students' PCs.
  explorer dist
) else (
  echo Build failed - see messages above.
)
pause
