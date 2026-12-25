@echo off
title ESP32-S3 OV3660 Live Viewer (AUTO: USB-OTG / USB-UART -> Wi-Fi)
python -u "%~dp0pc_dual_client.py" --mode auto --port auto --baud 2000000 --url http://192.168.61.140:81/stream --framesize 13 --quality 12
pause
