@echo off
setlocal
set "LOCAL_CF=%~dp0tools\cloudflared.exe"
if exist "%LOCAL_CF%" (
    set "CF_BIN=%LOCAL_CF%"
) else (
    where cloudflared >nul 2>nul
    if errorlevel 1 (
        echo [XATO] cloudflared topilmadi!
        echo O'rnatish uchun PowerShell da bajaring:
        echo   winget install Cloudflare.cloudflared
        pause
        exit /b 1
    )
    set "CF_BIN=cloudflared"
)
echo === Cloudflare HTTPS Tunnel (http://127.0.0.1:8095) ===
echo Hosil bo'lgan https://....trycloudflare.com manzilini:
echo   - Robot telefonida:   https://.../robot
echo   - Operator PC/telda:  https://.../operator
"%CF_BIN%" tunnel --url http://127.0.0.1:8095
pause
