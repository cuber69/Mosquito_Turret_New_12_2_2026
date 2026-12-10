@echo off
rem Runs the app with Python so "Detect mosquito" works.
cd /d "%~dp0host_vision"
python -B app.py
if errorlevel 1 pause
