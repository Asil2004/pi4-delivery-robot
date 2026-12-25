@echo off
python "%~dp0test_hp60c.py" --live --out "%~dp0output"
if errorlevel 1 pause
