#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
THỬ / ĐÁNH GIÁ MÔ HÌNH bằng ĐÚNG CODE NHẬN DIỆN CỦA ROBOT (best.onnx hoặc best.pt)

  python training/test_model.py                                    # camera của robot, hiện FPS
  python training/test_model.py --source video_nhom_gui.mp4        # video
  python training/test_model.py --source anh_moi/                  # thư mục ảnh (xem từng ảnh)
  python training/test_model.py --save-every 1 --conf 0.15        # camera, lưu ảnh có khung mỗi 1 s vào
                                                                   # logs/camtest/ (xem từ laptop: http.server)
  python training/test_model.py --web 8000                         # XEM CAMERA TỪ LAPTOP cùng Wi-Fi: in ra địa chỉ
                                                                   # http://<IP Pi>:8000 (ảnh trực tiếp + ảnh đã lưu)
  python training/test_model.py --save-every 0.5 --label tram_1    # THU ẢNH ĐỂ HỌC THÊM: ảnh GỐC (không vẽ khung)
                                                                   # vào logs/dulieu_pi/tram_1/ – mỗi lần chỉ để
                                                                   # ĐÚNG 1 trụ của trạm đó trong khung hình
  python training/test_model.py --hieu-chinh 1.0                   # HIỆU CHỈNH KHOẢNG CÁCH: đặt robot thẳng trước 1 trụ,
                                                                   # mặt kính camera cách mặt giấy số ĐÚNG 1,00 m
                                                                   # -> tự tính chiều cao chữ số, lưu hieu_chinh.json
  python training/test_model.py --eval dataset --split test        # ĐÁNH GIÁ có nhãn: đúng / nhầm / bỏ sót
                                                                   # theo từng trạm + logs/eval_*.csv

Đánh giá (IoU ≥ 0.5): mỗi nhãn thật được ghép với 1 khung dự đoán cùng vị trí.
  ĐÚNG      : cùng vị trí, cùng lớp
  NHẦM TRẠM : cùng vị trí nhưng khác lớp (nguy hiểm nhất: robot dừng sai trạm)
  BỎ SÓT    : có trạm nhưng không nhận ra
  BÁO GIẢ   : nhận ra trạm ở chỗ không có
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from collections import Counter
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_DIR))

from robot import config as cfg  # noqa: E402
from robot.common import focal_norm  # noqa: E402
from robot.calib import apply_file, calib_path, marker_updates, new_marker_h, save  # noqa: E402
from robot.detector import check_classes, create_detector  # noqa: E402

IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp"}


def draw(frame, dets, fps, ms):
    """Khoanh vùng trạm nhận ra (khung + nhãn 'TRAM 1  87%  0.92m') + dòng trạng thái trên cùng."""
    import cv2
    from robot.display import draw_boxes
    h, w = frame.shape[:2]
    n = draw_boxes(frame, dets, cfg, focal_norm(cfg.CAMERA_VFOV_DEG))
    s = max(0.5, min(1.1, w / 900.0))
    bar = int(34 * s / 0.7)
    cv2.rectangle(frame, (0, 0), (w, bar), (0, 0, 0), -1)
    msg = f"NHAN DIEN: {n} tram" if n else "KHONG THAY TRAM"
    cv2.putText(frame, msg, (8, bar - 10), cv2.FONT_HERSHEY_SIMPLEX, s, (0, 255, 0) if n else (0, 200, 255), 2,
                cv2.LINE_AA)
    info = f"{fps:.1f} FPS  {ms:.0f} ms"
    (tw, _), _ = cv2.getTextSize(info, cv2.FONT_HERSHEY_SIMPLEX, s * 0.8, 2)
    cv2.putText(frame, info, (w - tw - 8, bar - 10), cv2.FONT_HERSHEY_SIMPLEX, s * 0.8, (255, 255, 255), 2,
                cv2.LINE_AA)
    return frame


WEB_INDEX = """<!doctype html><html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Camera robot</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
img{max-width:100%;height:auto}a{color:#7cf}#t{padding:6px}</style></head><body>
<div id="t">Camera robot – TRỰC TIẾP (khung xanh = trạm nhận ra) · <a href="anh.html">xem ảnh đã lưu</a></div>
<img id="i" src="moi_nhat.jpg" alt="camera">
<script>var i=document.getElementById('i');function next(){setTimeout(function(){i.src='moi_nhat.jpg?'+Date.now()},150)}
i.onload=next;i.onerror=next;</script>
</body></html>
"""


def write_gallery(save_dir: Path, names) -> None:
    """anh.html: tất cả ảnh đã lưu (mới nhất trước) – bấm vào ảnh để mở / tải về."""
    items = "".join(f'<a href="{n.name}"><img src="{n.name}" loading="lazy" title="{n.name}"></a>'
                    for n in reversed(list(names)))
    (save_dir / "anh.html").write_text(
        '<!doctype html><html lang="vi"><head><meta charset="utf-8"><meta name="viewport" '
        'content="width=device-width,initial-scale=1"><title>Ảnh camera robot</title><style>'
        'body{margin:0;background:#111;color:#eee;font-family:sans-serif}img{width:320px;max-width:48vw;margin:2px}'
        'a{color:#7cf}</style></head><body><p>&nbsp;<a href="index.html">← ảnh trực tiếp</a> · bấm ảnh để mở, '
        'chuột phải → Lưu ảnh</p>' + items + "</body></html>", encoding="utf-8")


def start_web(directory: Path, port: int) -> None:
    """Máy chủ web nhỏ trên Pi để xem camera từ laptop / điện thoại cùng Wi-Fi."""
    from robot.webview import start_web as _start
    _start(directory, port)


def describe(dets) -> list:
    """Chế độ không màn hình: (lớp, độ tin cậy, khoảng cách ước lượng tới biển trạm hoặc None)."""
    fn = focal_norm(cfg.CAMERA_VFOV_DEG)
    out = []
    for d in dets:
        station = next((s for s in cfg.STATIONS.values() if s["class"] == d.cls), None)
        dist = round(fn * station["marker_h_m"] / max(d.h, 1e-3), 2) if station else None
        out.append((d.cls, round(d.conf, 2), f"~{dist} m" if dist is not None else "-"))
    return out


def iou(a, b) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def read_labels(path: Path, names: dict):
    out = []
    if path.exists():
        for line in path.read_text().splitlines():
            f = line.split()
            if len(f) == 5:
                c, cx, cy, w, h = int(f[0]), *map(float, f[1:])
                out.append((names.get(c, str(c)), (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)))
    return out


def evaluate(det, root: Path, split: str, iou_thr: float = 0.5):
    import cv2
    from training.check_dataset import SPLIT_ALIASES, find_splits
    splits = find_splits(root)                      # kiểu Ultralytics (images/test) hoặc Roboflow (test/images)
    want = SPLIT_ALIASES.get(split, split)
    if want in splits:
        img_dir, lab_dir = splits[want]
    elif splits:
        raise SystemExit(f"Không có tập '{split}' trong {root} (có: {', '.join(splits)})")
    else:
        img_dir = lab_dir = root                    # thư mục phẳng: ảnh + .txt cùng chỗ
    files = sorted(p for p in img_dir.rglob("*") if p.suffix.lower() in IMG_EXT)
    if not files:
        raise SystemExit(f"Không có ảnh trong {img_dir}")
    names = {i: n for i, n in enumerate(cfg.MODEL_CLASSES)} if getattr(cfg, "MODEL_CLASSES", None) else det.names
    stat = {n: Counter() for n in names.values()}
    rows, times = [], []
    for p in files:
        frame = cv2.imread(str(p))
        if frame is None:
            continue
        dets = det.detect(frame)
        times.append(det.last_ms)
        gts = read_labels(lab_dir / (p.stem + ".txt"), names)
        used = set()
        for gcls, gbox in gts:
            best, bi = 0.0, -1
            for i, d in enumerate(dets):
                if i in used:
                    continue
                v = iou(gbox, (d.x1, d.y1, d.x2, d.y2))
                if v > best:
                    best, bi = v, i
            st = stat.setdefault(gcls, Counter())
            if bi >= 0 and best >= iou_thr:
                used.add(bi)
                if dets[bi].cls == gcls:
                    st["dung"] += 1
                else:
                    st["nham"] += 1
                    rows.append((p.name, "NHẦM TRẠM", gcls, dets[bi].cls, f"{dets[bi].conf:.2f}"))
            else:
                st["bo_sot"] += 1
                rows.append((p.name, "BỎ SÓT", gcls, "", ""))
        for i, d in enumerate(dets):
            if i not in used:
                stat.setdefault(d.cls, Counter())["bao_gia"] += 1
                rows.append((p.name, "BÁO GIẢ", "", d.cls, f"{d.conf:.2f}"))
    print(f"\nĐánh giá {len(files)} ảnh ({img_dir}) – mô hình {getattr(det, 'version', '?')}, "
          f"trung bình {sum(times) / max(1, len(times)):.0f} ms/ảnh trên máy này")
    print(f"{'lớp':8s} {'đúng':>6s} {'nhầm':>6s} {'bỏ sót':>7s} {'báo giả':>8s} {'recall':>7s} {'precision':>9s}")
    for n, st in stat.items():
        gt = st["dung"] + st["nham"] + st["bo_sot"]
        pr = st["dung"] + sum(1 for r in rows if r[1] in ("NHẦM TRẠM", "BÁO GIẢ") and r[3] == n)
        rec = st["dung"] / gt if gt else float("nan")
        prec = st["dung"] / pr if pr else float("nan")
        print(f"{n:8s} {st['dung']:6d} {st['nham']:6d} {st['bo_sot']:7d} {st['bao_gia']:8d} {rec:7.2f} {prec:9.2f}")
    out = PROJECT_DIR / cfg.LOG_DIR / time.strftime(f"eval_{split}_%Y%m%d_%H%M%S.csv")
    out.parent.mkdir(exist_ok=True)
    with open(out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["anh", "loi", "lop_that", "lop_du_doan", "do_tin_cay"])
        w.writerows(rows)
    print(f"Danh sách lỗi ({len(rows)} dòng): {out}")
    return stat, rows


class CalibCollector:
    """--hieu-chinh: gom khoảng cách đo được của trụ GẦN NHẤT (khung cao nhất) rồi tính lại chiều cao chữ số."""
    TIMEOUT_S = 60.0

    def __init__(self, real_m: float, n: int):
        self.real = real_m
        self.n = max(5, n)
        self.samples = []            # (lớp, khoảng cách đo theo số hiện tại)
        self.t0 = time.monotonic()
        self.fn = focal_norm(cfg.CAMERA_VFOV_DEG)
        print(f"HIỆU CHỈNH KHOẢNG CÁCH: trụ đặt THẲNG TRƯỚC camera, mặt kính cách mặt giấy số {real_m:.2f} m. "
              f"Giữ robot + trụ đứng yên, đang đo {self.n} lần...", flush=True)

    def feed(self, dets) -> bool:
        if time.monotonic() - self.t0 > self.TIMEOUT_S:
            return True
        best = max(dets, key=lambda d: d.h, default=None)
        st = next((s for s in cfg.STATIONS.values() if best is not None and s["class"] == best.cls), None)
        if st is None:
            return False
        d = self.fn * st["marker_h_m"] / max(best.h, 1e-3)
        self.samples.append((best.cls, d))
        print(f"  lần {len(self.samples):2d}: {best.cls}  tin cậy {best.conf:.2f}  máy đo {d:.3f} m", flush=True)
        return len(self.samples) >= self.n

    def finish(self) -> int:
        if len(self.samples) < 5:
            print(f"KHÔNG ĐỦ SỐ ĐO ({len(self.samples)} lần trong {self.TIMEOUT_S:.0f} s): camera không thấy trụ. "
                  "Kiểm tra: trụ ở giữa khung hình, đủ sáng, không bị gạch / tay che camera.")
            return 1
        cls = Counter(c for c, _ in self.samples).most_common(1)[0][0]
        vals = sorted(d for c, d in self.samples if c == cls)
        st = next(s for s in cfg.STATIONS.values() if s["class"] == cls)
        old = st["marker_h_m"]
        new = new_marker_h(old, vals, self.real)
        spread = (vals[-1] - vals[0]) / max(vals[len(vals) // 2], 1e-6)
        print(f"\nTrụ {cls}: máy đo trung vị {vals[len(vals) // 2]:.3f} m (dao động {vals[0]:.2f}–{vals[-1]:.2f} m), "
              f"thật {self.real:.2f} m")
        if spread > 0.25:
            print("  !! Số đo dao động quá 25 % – robot/trụ bị rung hoặc nhận nhầm. Đo lại, giữ yên.")
            return 1
        if not (0.01 <= new <= 0.30):
            print(f"  !! Kết quả {new * 100:.1f} cm vô lý – kiểm tra lại thước đo / trụ đúng thẳng trước camera.")
            return 1
        path = calib_path(cfg, PROJECT_DIR)
        save(path, {"marker_h_m": marker_updates(cfg, new)})
        print(f"  Chiều cao chữ số: {old * 100:.2f} cm -> {new * 100:.2f} cm (áp cho cả 3 trạm, cùng cỡ chữ)")
        print(f"  ĐÃ LƯU {path}. main.py tự dùng từ lần chạy sau. Kiểm tra: chạy lại lệnh này, máy phải báo ≈ "
              f"{self.real:.2f} m.")
        return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=cfg.MODEL_PATH)
    ap.add_argument("--source", default="camera", help="camera | thư mục ảnh | file video")
    ap.add_argument("--eval", default=None, help="thư mục dataset (images/<split>, labels/<split>)")
    ap.add_argument("--split", default="test")
    ap.add_argument("--imgsz", type=int, default=cfg.YOLO_IMGSZ)
    ap.add_argument("--conf", type=float, default=cfg.YOLO_CONF)
    ap.add_argument("--save-every", type=float, default=0.0,
                    help="camera/video: cứ bao nhiêu giây lưu 1 ảnh có vẽ khung vào logs/camtest/ (0 = không lưu)")
    ap.add_argument("--label", default=None,
                    help="kèm --save-every: lưu thêm ảnh GỐC vào logs/dulieu_pi/<label>/ (thu dữ liệu học thêm)")
    ap.add_argument("--web", type=int, default=0, metavar="CỔNG",
                    help="mở trang xem camera cho laptop cùng Wi-Fi (vd --web 8000; tự bật --save-every 1)")
    ap.add_argument("--hieu-chinh", type=float, default=0.0, metavar="MÉT",
                    help="khoảng cách THẬT (m) từ mặt kính camera tới mặt giấy số của trụ đang đặt thẳng trước "
                         "robot (vd 1.0) -> đo 25 lần, tính lại chiều cao chữ số, lưu hieu_chinh.json")
    ap.add_argument("--so-lan", type=int, default=25, help="kèm --hieu-chinh: số lần đo lấy trung vị")
    ap.add_argument("--no-gui", action="store_true", help="không mở cửa sổ (chỉ in chữ / xem qua --web)")
    ap.add_argument("--fullscreen", action="store_true", help="cửa sổ camera kín màn hình")
    args = ap.parse_args()
    note = apply_file(cfg, PROJECT_DIR)
    if note:
        print(note)

    import cv2
    det = create_detector(args.model, args.imgsz, args.conf, cfg.YOLO_IOU)
    errors, notes = check_classes(det.names, cfg)
    for e in errors:
        print("LỖI LỚP:", e)
    for n in notes:
        print("Lưu ý:", n)
    if args.eval:
        evaluate(det, Path(args.eval), args.split)
        return
    from robot.display import find_display
    screen = "" if (args.no_gui or args.hieu_chinh > 0) else find_display()
    gui = bool(screen)
    if gui:
        try:
            cv2.namedWindow("test", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("test", 960, 720)
            if args.fullscreen:
                cv2.setWindowProperty("test", cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
            print(f"Cửa sổ camera hiện trên MÀN HÌNH CỦA PI ({screen}). Thoát: Ctrl+C ở đây hoặc Esc trên bàn phím Pi.")
        except cv2.error as exc:
            print(f"Không mở được cửa sổ trên màn hình {screen} ({exc}) – chỉ in chữ.")
            gui = False
    elif not args.no_gui and args.hieu_chinh <= 0:
        print("Không thấy màn hình: Pi chưa chạy desktop / chưa cắm màn HDMI -> chỉ in chữ "
              "(xem ảnh có khung qua laptop: thêm --web 8000).")
    src = Path(args.source)
    if args.source != "camera" and src.is_dir():
        files = sorted(p for p in src.iterdir() if p.suffix.lower() in IMG_EXT)
        for p in files:
            frame = cv2.imread(str(p))
            dets = det.detect(frame)
            print(p.name, [(d.cls, round(d.conf, 2)) for d in dets])
            if gui:
                cv2.imshow("test", draw(frame, dets, 0, det.last_ms))
                if cv2.waitKey(0) & 0xFF == 27:
                    break
        return
    from robot.camera import Camera
    cam = Camera(cfg.CAMERA_BACKEND, cfg.CAMERA_INDEX, cfg.FRAME_WIDTH, cfg.FRAME_HEIGHT, cfg.CAMERA_FLIP,
                 video_path=None if args.source == "camera" else args.source).start()
    fps, last = 0.0, time.monotonic()
    save_dir, next_save, saved = None, 0.0, []
    if args.web and args.save_every <= 0:
        args.save_every = 1.0
    if args.save_every > 0:
        save_dir = PROJECT_DIR / cfg.LOG_DIR / "camtest"
        save_dir.mkdir(parents=True, exist_ok=True)
        for old in save_dir.glob("*.jpg"):
            old.unlink()
        print(f"Lưu ảnh mỗi {args.save_every:g} s vào {save_dir} (giữ 120 ảnh mới nhất, ảnh mới nhất: moi_nhat.jpg)")
        (save_dir / "index.html").write_text(WEB_INDEX, encoding="utf-8")
        write_gallery(save_dir, [])
        if args.web:
            start_web(save_dir, args.web)
    raw_dir, raw_n = None, 0
    if save_dir is not None and args.label:
        raw_dir = PROJECT_DIR / cfg.LOG_DIR / "dulieu_pi" / args.label
        raw_dir.mkdir(parents=True, exist_ok=True)
        raw_n = len(list(raw_dir.glob("*.jpg")))
        print(f"THU DỮ LIỆU '{args.label}': ảnh gốc vào {raw_dir} (đang có {raw_n} ảnh). "
              f"Chỉ để 1 trụ {args.label} trong khung; đổi khoảng cách 0,5–2,5 m, xoay robot trái/phải.")
    calib = CalibCollector(args.hieu_chinh, args.so_lan) if args.hieu_chinh > 0 else None
    next_print = 0.0
    try:
        while True:
            frame, _ = cam.read()
            if frame is None:
                time.sleep(0.05)
                continue
            dets = det.detect(frame)
            if calib is not None and calib.feed(dets):
                break
            now = time.monotonic()
            fps = 0.9 * fps + 0.1 / max(1e-3, now - last) if fps else 1.0 / max(1e-3, now - last)
            last = now
            img = None
            if save_dir is not None:
                # ảnh trực tiếp: mọi khung hình, ghi file tạm rồi đổi tên (trình duyệt không đọc phải ảnh dở)
                img = draw(frame.copy(), dets, fps, det.last_ms)
                tmp = save_dir / "moi_nhat.tmp.jpg"
                cv2.imwrite(str(tmp), img)
                os.replace(tmp, save_dir / "moi_nhat.jpg")
            if save_dir is not None and now >= next_save:
                next_save = now + args.save_every
                name = save_dir / time.strftime("%H%M%S.jpg")
                cv2.imwrite(str(name), img)
                if raw_dir is not None:
                    raw_n += 1
                    cv2.imwrite(str(raw_dir / time.strftime(f"{args.label}_%H%M%S_{raw_n:04d}.jpg")), frame,
                                [cv2.IMWRITE_JPEG_QUALITY, 92])
                    if raw_n % 20 == 0:
                        print(f"   >> đã thu {raw_n} ảnh {args.label}")
                saved.append(name)
                while len(saved) > 120:
                    saved.pop(0).unlink(missing_ok=True)
                write_gallery(save_dir, saved)
            if gui:
                cv2.imshow("test", draw(frame.copy(), dets, fps, det.last_ms))
                if cv2.waitKey(1) & 0xFF == 27:
                    break
            if calib is None and (not gui or now >= next_print):
                next_print = now + 1.0                  # có cửa sổ: vẫn in chữ mỗi 1 s để xem ở remote shell
                print(f"{fps:5.1f} FPS {det.last_ms:5.0f} ms", describe(dets), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()
    if calib is not None:
        return calib.finish()


if __name__ == "__main__":
    sys.exit(main())
