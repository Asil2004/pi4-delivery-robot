@echo off
title ESP32-S3 OV3660 Live Viewer (USB AUTO: OTG / UART)
python -u "%~dp0pc_dual_client.py" --mode usb --port auto --baud 2000000 --framesize 13 --quality 12
pause
