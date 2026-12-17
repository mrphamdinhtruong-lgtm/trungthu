# -*- coding: utf-8 -*-
"""Xem màn hình robot / camera từ laptop hoặc điện thoại CÙNG Wi-Fi với Pi qua trình duyệt.

Chương trình ghi ảnh mới nhất vào 1 thư mục (moi_nhat.jpg, ghi file tạm rồi đổi tên nên trình duyệt
không đọc phải ảnh dở); máy chủ web nhỏ phục vụ thư mục đó, trang index.html tự tải ảnh mới liên tục.
"""
from __future__ import annotations

import functools
import logging
import os
import socket
import subprocess
import threading
from pathlib import Path
from typing import List

log = logging.getLogger(__name__)

LIVE_NAME = "moi_nhat.jpg"

INDEX_HTML = """<!doctype html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>{title}</title>
<style>body{{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}}
img{{max-width:100%;height:auto}}a{{color:#7cf}}#t{{padding:6px}}</style></head><body>
<div id="t">{title} – TRỰC TIẾP{extra}</div>
<img id="i" src="{live}" alt="camera">
<script>var i=document.getElementById('i');function next(){{setTimeout(function(){{i.src='{live}?'+Date.now()}},150)}}
i.onload=next;i.onerror=next;</script>
</body></html>
"""


def write_index(directory: Path, title: str, extra: str = "") -> None:
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "index.html").write_text(INDEX_HTML.format(title=title, extra=extra, live=LIVE_NAME),
                                          encoding="utf-8")


def save_live(directory: Path, img) -> None:
    """Ghi ảnh BGR làm ảnh trực tiếp (nguyên tử)."""
    import cv2
    tmp = directory / ("tmp_" + LIVE_NAME)
    if cv2.imwrite(str(tmp), img, [cv2.IMWRITE_JPEG_QUALITY, 80]):
        os.replace(tmp, directory / LIVE_NAME)


def lan_ips() -> List[str]:
    ips: List[str] = []
    try:
        ips = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout.split()
    except Exception:
        pass
    if not ips:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect(("10.255.255.255", 1))
                ips = [s.getsockname()[0]]
        except Exception:
            ips = ["<IP của Pi>"]
    return [ip for ip in ips if ":" not in ip] or ips


def start_web(directory: Path, port: int) -> List[str]:
    """Mở máy chủ web (luồng nền) phục vụ `directory` ở cổng `port`; trả về các địa chỉ để mở trên laptop."""
    import http.server

    class Quiet(http.server.SimpleHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def end_headers(self):
            self.send_header("Cache-Control", "no-store")
            super().end_headers()

    handler = functools.partial(Quiet, directory=str(directory))
    srv = http.server.ThreadingHTTPServer(("0.0.0.0", port), handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    urls = [f"http://{ip}:{port}" for ip in lan_ips()]
    print("XEM TRÊN LAPTOP / ĐIỆN THOẠI (cùng Wi-Fi với Pi), mở trình duyệt:", flush=True)
    for u in urls:
        print(f"    {u}", flush=True)
    return urls
