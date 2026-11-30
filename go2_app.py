"""Go2 앱 시작점 (.exe의 진입점). 창 없이 켜지는 프로그램이라 화면 출력이 없어서, 로그는 파일로 보내요.
파이썬으로 시험할 때: python go2_app.py"""
import os
import sys

import paths

if sys.stdout is None or sys.stderr is None:   # PyInstaller --windowed: 콘솔이 없음 → 로그 파일로
    os.makedirs(os.path.join(paths.DATA, "logs"), exist_ok=True)
    _log = open(os.path.join(paths.DATA, "logs", "go2_app.log"), "a", encoding="utf-8", buffering=1)
    sys.stdout = sys.stdout or _log
    sys.stderr = sys.stderr or _log

import dashboard  # noqa: E402

if __name__ == "__main__":
    dashboard.main(["--app"] + sys.argv[1:])
