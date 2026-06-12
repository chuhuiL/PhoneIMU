@echo off
chcp 65001 >nul
title PhoneIMU HeadPose Server
cd /d "%~dp0"
where python >nul 2>nul
if errorlevel 1 (echo [错误] 未找到 Python & pause & exit /b 1)
echo [1/2] 安装依赖...
python -m pip install websockets numpy matplotlib -q
echo [2/2] 启动 HeadPose 服务器 (端口 8765)...
python run_headpose_server.py
pause
