@echo off
cd /d "%~dp0"
echo === Street Robot Relay Server (http://0.0.0.0:8095) ===
echo Operator panel: http://127.0.0.1:8095/operator
echo Robot PWA:      http://127.0.0.1:8095/robot
python server.py --host 0.0.0.0 --port 8095
pause
