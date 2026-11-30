"""경로와 '한 번만 등록' 설정 저장.

- RES : 프로그램에 같이 들어 있는 파일(web/, models/). .exe로 묶으면 임시 압축 폴더라서 읽기만 해요.
- DATA: 녹화·사진·지도·로그를 쌓는 곳. .exe면 사용자 폴더(%APPDATA%\\Go2), 파이썬으로 실행하면 프로젝트 폴더.
- 접속 정보(로봇 IP, AES 키)는 사용자 폴더의 config.json에 저장해요. 저장소 폴더에는 두지 않아서 실수로 공개될 일이 없어요.
"""
import json
import os
import sys

FROZEN = bool(getattr(sys, "frozen", False))
RES = getattr(sys, "_MEIPASS", None) or os.path.dirname(os.path.abspath(__file__))


def _user_dir():
    if os.name == "nt":
        return os.path.join(os.environ.get("APPDATA") or os.path.expanduser("~"), "Go2")
    return os.path.join(os.environ.get("XDG_CONFIG_HOME") or os.path.expanduser("~/.config"), "go2")


USER_DIR = _user_dir()
DATA = USER_DIR if FROZEN else os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(USER_DIR, "config.json")
CONFIG_KEYS = ("UNITREE_ROBOT_IP", "UNITREE_AES_128_KEY")


def read_config():
    try:
        with open(CONFIG, encoding="utf-8") as f:
            d = json.load(f)
        return {k: str(d[k]) for k in CONFIG_KEYS if d.get(k)}
    except (OSError, ValueError):
        return {}


def save_config(updates):
    """config.json에 접속 정보를 합쳐서 저장 (임시 파일에 쓴 뒤 바꿔치기)"""
    cfg = read_config()
    cfg.update({k: v for k, v in updates.items() if k in CONFIG_KEYS and v})
    os.makedirs(USER_DIR, exist_ok=True)
    tmp = CONFIG + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)
    try:
        os.chmod(tmp, 0o600)
    except OSError:
        pass
    os.replace(tmp, CONFIG)


def load_user_config():
    """저장된 접속 정보를 환경변수로 (이미 설정된 환경변수가 우선, .env보다는 먼저)"""
    for k, v in read_config().items():
        os.environ.setdefault(k, v)
