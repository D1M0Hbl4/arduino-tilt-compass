@echo off
chcp 65001 >nul
cd /d "%~dp0"

set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM3"

where python >nul 2>nul
if errorlevel 1 (
  echo Не найден python. Установите Python 3 и включите "Add to PATH".
  pause
  exit /b 1
)

echo Порт: %PORT%
echo Откройте в браузере: http://127.0.0.1:8000
echo.
python serve.py --port %PORT%
pause
