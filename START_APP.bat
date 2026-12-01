@echo off
rem Two-Post Lifter - start the control app (needs Python 3.8+ from python.org)
cd /d "%~dp0app"
where pythonw >nul 2>nul && (start "" pythonw lifter_app.py & exit /b)
where python >nul 2>nul && (python lifter_app.py & exit /b)
where py >nul 2>nul && (py lifter_app.py & exit /b)
echo Python was not found. Install it from https://www.python.org/downloads/ (tick "Add python.exe to PATH").
pause