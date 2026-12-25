@echo off
title ESP32-S3 OV3660 Live Viewer (Wi-Fi)
python -u "%~dp0pc_dual_client.py" --mode wifi --url http://192.168.61.140:81/stream --framesize 10 --quality 14
pause
