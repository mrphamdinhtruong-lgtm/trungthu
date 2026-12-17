# -*- coding: utf-8 -*-
"""HIỆU CHỈNH RIÊNG CỦA ROBOT – file hieu_chinh.json (nằm trên Pi, KHÔNG đưa lên git nên git pull không ghi đè).

  marker_h_m : chiều cao "thật" của chữ số trên trụ (m) cho từng lớp – để khoảng cách camera đo ra ĐÚNG mét
               (tạo bằng: python training/test_model.py --hieu-chinh 1.0)
  odom_scale : quãng đường THẬT / quãng đường encoder – để robot đi đúng số mét khi trụ đã khuất khỏi camera
               (tạo bằng: python tools/motor_test.py di --dai 1.0)

main.py và test_model.py tự đọc file này lúc khởi động (không có file = dùng số trong robot/config.py).
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path
from statistics import median
from typing import Dict, Iterable, List, Optional

ODOM_SCALE_RANGE = (0.6, 1.5)     # ngoài khoảng này = đo nhầm (gõ sai số, bánh trượt...) -> không lưu
MARKER_RANGE = (0.01, 0.30)       # chiều cao chữ số hợp lý (m)


def calib_path(cfg, project_dir) -> Path:
    """Biến môi trường ROBOT_CALIB_FILE (nếu đặt) thay cho cfg.CALIB_FILE – dùng khi kiểm thử."""
    p = Path(os.environ.get("ROBOT_CALIB_FILE") or getattr(cfg, "CALIB_FILE", "hieu_chinh.json"))
    return p if p.is_absolute() else Path(project_dir) / p


def load(path) -> dict:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save(path, updates: dict) -> dict:
    """Gộp `updates` vào file hiện có (giữ các mục khác), ghi kèm thời gian."""
    data = load(path)
    for k, v in updates.items():
        if isinstance(v, dict) and isinstance(data.get(k), dict):
            data[k].update(v)
        else:
            data[k] = v
    data.setdefault("ngay_do", {})
    for k in updates:
        if k != "ngay_do":
            data["ngay_do"][k] = time.strftime("%Y-%m-%d %H:%M")
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    return data


def apply(cfg, data: dict) -> List[str]:
    """Áp số hiệu chỉnh vào cfg (đang chạy). Trả về danh sách mô tả để in ra."""
    notes = []
    mh = data.get("marker_h_m")
    if isinstance(mh, dict):
        for st in cfg.STATIONS.values():
            v = mh.get(st["class"])
            if isinstance(v, (int, float)) and MARKER_RANGE[0] <= v <= MARKER_RANGE[1]:
                if abs(v - st["marker_h_m"]) > 1e-9:
                    notes.append(f"{st['class']}: chữ số {st['marker_h_m'] * 100:.2f} -> {v * 100:.2f} cm")
                st["marker_h_m"] = float(v)
    s = data.get("odom_scale")
    if isinstance(s, (int, float)) and ODOM_SCALE_RANGE[0] <= s <= ODOM_SCALE_RANGE[1]:
        cfg.ODOM_SCALE = float(s)
        notes.append(f"quãng đường encoder × {s:.3f}")
    return notes


def apply_file(cfg, project_dir) -> str:
    """Đọc hieu_chinh.json (nếu có) và áp vào cfg. Trả về 1 dòng mô tả ('' nếu không có file)."""
    path = calib_path(cfg, project_dir)
    if not path.exists():
        return ""
    notes = apply(cfg, load(path))
    return f"Hiệu chỉnh ({path.name}): " + ("; ".join(notes) if notes else "không có số hợp lệ")


# ---------------------------------------------------------------- tính toán (dùng chung cho công cụ + kiểm thử)
def new_marker_h(old_h: float, measured: Iterable[float], real_m: float) -> Optional[float]:
    """Khoảng cách tỉ lệ thuận chiều cao chữ số: h_mới = h_cũ × thật / đo (lấy trung vị các lần đo)."""
    vals = [m for m in measured if m > 0]
    if not vals or real_m <= 0:
        return None
    return old_h * real_m / median(vals)


def new_odom_scale(raw_m: float, real_m: float) -> Optional[float]:
    """Hệ số = quãng đường thật / quãng đường encoder (chưa nhân hệ số cũ)."""
    if raw_m <= 0.05 or real_m <= 0:
        return None
    return real_m / raw_m


def marker_updates(cfg, value: float) -> Dict[str, float]:
    """Cùng cỡ chữ in trên cả 3 trụ -> áp 1 số cho mọi lớp trạm."""
    return {st["class"]: round(value, 5) for st in cfg.STATIONS.values()}
