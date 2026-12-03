@echo off
cd /d "%~dp0"
".venv\Scripts\python.exe" -B -u table_demo.py
if errorlevel 1 pause
