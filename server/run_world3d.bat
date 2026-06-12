@echo off
chcp 65001 >nul
title PhoneIMU World3D
cd /d "%~dp0"
python run_headpose_server.py --filter world3d
pause
