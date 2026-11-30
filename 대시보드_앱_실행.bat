@echo off
chcp 65001 >nul
cd /d "%~dp0"
rem 주소창 없는 앱 창으로 열기 (.exe와 같은 방식). 처음엔 연결 마법사가 떠요.
start "" ".venv\Scripts\pythonw.exe" go2_app.py
