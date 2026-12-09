# prefs.py - lưu vài thiết lập nhỏ trên flash (thay Preferences namespace "mousemode"):
# chế độ đã chọn ("mode"), kiểu quay IN-PLACE / CURVE ("curve").
import json
import config as C

_cache = None


def _load():
    global _cache
    if _cache is None:
        try:
            with open(C.MODE_FILE) as f:
                _cache = json.loads(f.read())
        except (OSError, ValueError):
            _cache = {}
    return _cache


def get(key, default=None):
    return _load().get(key, default)


def put(key, value):
    d = _load()
    if d.get(key) == value:
        return                    # tránh ghi flash không cần thiết
    d[key] = value
    try:
        with open(C.MODE_FILE, "w") as f:
            f.write(json.dumps(d))
    except OSError:
        pass
