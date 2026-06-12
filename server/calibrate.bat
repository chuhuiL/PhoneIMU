@echo off
chcp 65001 >nul
title 安装轴向标定
cd /d "%~dp0"
python calibrate_mounting.py
pause
