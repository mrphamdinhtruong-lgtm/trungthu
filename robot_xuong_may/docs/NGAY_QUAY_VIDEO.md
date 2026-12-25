# KẾ HOẠCH NGÀY QUAY VIDEO BÁO CÁO – MỤC TIÊU 17:00

Trạng thái lúc bắt đầu: Arduino chạy firmware la bàn (đã KHỚP), la bàn đọc đúng chiều, encoder FL/RL/RR đúng,
nguồn Pi dùng chung pin ổn định. **Còn lại:** bánh FR không quay · chưa kiểm chiều quay sau khi đảo `MOTOR_INVERT`
· chưa có mô hình YOLO trên Pi · chưa chạy tự động.

Ảnh chỗ đo bánh FR: `docs/img/sua_banh_FR.png` · ảnh dựng sân chạy tự động: `docs/img/san_chay_tu_dong.png`.

## 0. An toàn – đọc trước

| Quy tắc | Lý do |
|---|---|
| Hàn bất cứ gì trên Arduino: **rút USB + rút chip 328P khỏi đế trước** | 2 chip đã chết ngay sau khi hàn |
| Pi chỉ lấy **1 nguồn**: adapter **hoặc** pin qua mạch hạ áp | 2 nguồn 5 V cùng lúc → dòng ngược |
| Thử bánh bằng điện: **kê robot lên**, 4 bánh không chạm sàn | bánh quay bất ngờ |
| Chạy trên sàn: **tay đặt ở công tắc động cơ** | dừng ngay khi chạy sai |
| Pin 3S đo bằng đồng hồ trước khi quay: **≥ 11,4 V** (đầy 12,6 V) | pin yếu → sụt áp, Arduino / Pi khởi động lại |

## 1. Lịch

| Giờ | Việc | Xong khi |
|---|---|---|
| 08:00 | Khởi động, cập nhật code, **nạp firmware** | `5032c5d8 … KHỚP` |
| 08:10 | **Sửa bánh FR** theo ảnh `sua_banh_FR.png` | bánh FR quay |
| 08:55 | Kiểm **4 bánh**: chiều quay + encoder | 4 bánh ĐẠT, cả 4 quay TIẾN |
| 09:10 | Tải `best.pt` lên GitHub → người viết code xuất ONNX | có `models/best.onnx` |
| 09:20 | Lắp ráp hoàn chỉnh, cố định dây, **đo 4 kích thước** (mục 2.5) | gửi số đo |
| 13:30 | Cập nhật code + mô hình, thử camera và mô hình | thấy `tram_x` ≥ 0,55 |
| 13:50 | Chạy trên sàn không tải rồi có tải | không THIẾU LỰC, không xoay |
| 14:20 | Giao diện robot – **chế độ tay** | lái được 6 hướng |
| 14:40 | Dựng 3 trạm – **chạy tự động** | đi 1 → 2 → 3 |
| 15:40 | Diễn tập quay | — |
| 16:30 | Sạc / đo pin, dọn sân khấu | pin ≥ 12,2 V |
| **17:00** | **Quay chính thức** | — |

## 2. Từng bước

### 2.1 Khởi động + nạp firmware (Pi Connect → Remote shell)
Rút adapter Pi → bật pin → Pi lên (công tắc động cơ **TẮT**).
```bash
cd ~/trungthu/robot_xuong_may && git pull -q && git log --oneline -1 && .venv/bin/python flash_arduino.py
```
Đúng khi dòng cuối: `Arduino trả lời: I,ROBOT_FW,1.1.0,5032c5d8,… KHỚP cấu hình – nạp thành công!`
(Không cần `--port`: chương trình tự tìm cổng ACM0/ACM1/ACM2.)

### 2.2 Sửa bánh FR – xem ảnh `sua_banh_FR.png`
* **Bước A** – tắt hết nguồn, thang bíp: 9 phép đo A1…A9. Sai ở đâu sửa ở đó.
* **Bước B** – chỉ khi Bước A đạt hết mà bánh vẫn đứng im:
```bash
cd ~/trungthu/robot_xuong_may && .venv/bin/python tools/motor_test.py enc --duty-all 0 --seconds 30
```
  Trong 30 s của lượt "Chạy bánh FR": đo ENB (≈1–2 V), IN3/IN4 (1 chân 5 V, 1 chân 0 V), OUT3↔OUT4 (≈2–4 V).

### 2.3 Kiểm 4 bánh (robot kê lên)
```bash
cd ~/trungthu/robot_xuong_may && .venv/bin/python tools/motor_test.py enc; vcgencmd get_throttled
```
Đúng khi: 4 dòng `ĐẠT`, mỗi lượt chỉ bánh đó báo tốc độ; cả 4 bánh **quay TIẾN** (đứng sau robot nhìn theo
mũi tên tím: mép trên bánh chạy về phía mũi tên); lượt "CẢ 4 BÁNH" có xung cả 4; nguồn Pi ổn định.
Bánh nào quay LÙI → báo tên bánh, người viết code sửa `MOTOR_INVERT` (phải nạp lại).

### 2.4 Mô hình YOLO lên GitHub
github.com/mrphamdinhtruong-lgtm/trungthu → chọn nhánh `claude/garment-factory-robot-o0ae8s` → thư mục
`robot_xuong_may/models` → **Add file → Upload files** → kéo `best.pt` (+ `args.yaml`, `results.csv` nếu có) →
**Commit directly to the claude/garment-factory-robot-o0ae8s branch** → Commit changes.
Người viết code kiểm tra lớp (`0=tram_1, 1=tram_2, 2=tram_3`), xuất `best.onnx` và đẩy lại.

### 2.5 Lắp ráp + đo 4 kích thước (gửi số cho người viết code – chỉ sửa phía Pi, không nạp lại Arduino)

| Đo | Cách đo | Ghi vào `robot/config.py` |
|---|---|---|
| Tâm ống kính camera cách sàn | robot đứng trên sàn, thước đo thẳng đứng | `CAMERA_HEIGHT_M` |
| Camera chúc xuống bao nhiêu độ | nhìn thẳng ngang = 0 | `CAMERA_TILT_DEG` |
| Chiều cao thật của biển / khối số trạm (phần được khoanh nhãn khi train) | thước | `marker_h_m` của 3 trạm |
| Bề rộng robot kể cả bánh | thước | `ROBOT_HALF_WIDTH_M` = ½ bề rộng |

Cố định: cáp USB Arduino (dây rút vào khung), bó dây encoder, la bàn nằm phẳng (xa động cơ / pin nếu được), camera chắc.

### 2.6 Thử camera + mô hình (không cần màn hình)
```bash
cd ~/trungthu/robot_xuong_may && git pull -q && .venv/bin/python training/test_model.py
```
Đặt biển TRẠM 1 trước camera ở 0,5 m – 1 m – 2 m. Đúng khi in `('tram_1', 0.8…, '~1.0 m')` khớp thước (lệch < 15 %).
Lần lượt TRẠM 2, TRẠM 3. `Ctrl+C` để dừng. (ROBOT MENU mục 12 làm đúng việc này.)

### 2.7 Chạy trên sàn
```bash
cd ~/trungthu/robot_xuong_may && .venv/bin/python tools/motor_test.py load --load 0
cd ~/trungthu/robot_xuong_may && .venv/bin/python tools/motor_test.py load --load 25
```
Đúng khi không có `THIẾU LỰC`, không `DỪNG SỚM`, lệch hướng nhỏ, nguồn Pi ổn định.

### 2.8 Giao diện robot (Pi Connect → **Screen sharing** → bấm đúp ROBOT MENU → mục **11**)
Hoặc mở Terminal trên màn hình Pi: `cd ~/trungthu/robot_xuong_may && .venv/bin/python main.py`

| Phím | Việc |
|---|---|
| **F** | học màu sàn (phía trước robot phải trống) – nhấn ngay khi mở |
| **M** | chế độ tay: **W/S** tiến/lùi · **A/D** đi ngang · **Q/E** quay · **SPACE** dừng |
| **ENTER** (hoặc G) | chạy tự động |
| **P** | tạm dừng · **K** dừng khẩn · **R** reset · **ESC** thoát |

### 2.9 Dựng sân chạy tự động
* Sàn trống tối thiểu 3 × 3 m, đủ sáng.
* 3 biển TRẠM 1, 2, 3 đặt thành **tam giác cạnh ~2 m**, mặt biển quay vào giữa, **tâm biển cao ngang camera**
  (~25 cm), biển không bị chói đèn. Thứ tự 1 → 2 → 3 **theo chiều kim đồng hồ** nhìn từ trên (robot quay phải
  để tìm trạm kế: `search_dir = -1`) – xem `docs/img/san_chay_tu_dong.png`.
* Robot đặt giữa tam giác, đầu hướng về TRẠM 1 → nhấn **F** → **ENTER**.
* Robot: tìm TRẠM 1 → tiến tới → dừng ~45 cm → "ĐÃ ĐẾN TRẠM 1" đếm 15 s → TRẠM 2 → TRẠM 3 → lặp lại.
* Vật cản: đặt thùng màu khác sàn, cao ≥ 10 cm, trước robot < 0,8 m → "GẶP VẬT CẢN" → bỏ thùng → robot chạy tiếp.

## 3. Kịch bản quay video (~6–8 phút)

| # | Cảnh | Thời lượng | Ghi chú |
|---|---|---|---|
| 1 | Giới thiệu robot: khung, 4 bánh mecanum chữ X, Pi 4, Arduino, 2 L298N, la bàn, camera, pin | 45 s | quay cận từng bộ phận |
| 2 | Chế độ tay: tiến, lùi, **đi ngang trái/phải**, **quay tại chỗ**, đi chéo | 60 s | thế mạnh mecanum |
| 3 | Chở tải 25 kg tiến/lùi/ngang | 30 s | nếu bài 2.7 đạt |
| 4 | Màn hình nhận diện: khung xanh `tram_x` + khoảng cách | 30 s | quay màn hình Pi (Screen sharing) |
| 5 | **Chạy tự động** TRẠM 1 → 2 → 3, dừng chờ 15 s, màn hình "ĐANG DI CHUYỂN / ĐÃ ĐẾN TRẠM" | 2–3 phút | quay liền 1 cảnh |
| 6 | Vật cản: robot dừng "GẶP VẬT CẢN", bỏ vật → chạy tiếp | 30 s | |
| 7 | Dừng khẩn (nút / phím K) | 15 s | an toàn |

Mẹo: 1 người quay robot bằng điện thoại (ngang), 1 người ghi màn hình laptop đang mở Screen sharing
(Windows: Win+Alt+R, hoặc OBS). Quay thử 1 lần lúc 15:40, xem lại rồi mới quay chính thức.

## 4. Sự cố & xử lý nhanh

| Hiện tượng | Xử lý |
|---|---|
| Arduino im lặng | `ls /dev/ttyACM*` · cắm chặt cáp USB · nạp lại `flash_arduino.py`. Báo `not in sync` → chip hỏng → thay chip dự phòng |
| Bánh FR vẫn chết do L298N hỏng (Bước B3) | thay module L298N số 1 mới, đấu như cũ (tháo jumper ENA/ENB) |
| 1 encoder hỏng nhưng bánh quay | `DRIVE_OPEN_LOOP = True` trong `robot/config.py` (không cần nạp lại Arduino) |
| La bàn mất tín hiệu | chạy `main.py --no-compass` |
| Báo vật cản giả liên tục | nhấn **F** khi phía trước trống; vẫn bị → `main.py --no-floor` |
| Không thấy biển trạm | thử lại 2.6; biển ngang camera, ≤ 2,5 m, đủ sáng, không chói |
| Dừng quá xa / quá gần biển | đo lại chiều cao biển (`marker_h_m`) |
| `throttled` khác 0x0 | đo pin ≥ 11,4 V; kiểm tra dây nguồn mạch hạ áp → Pi |
| Robot xoay khi chạy thẳng | kiểm tra con lăn hình chữ X, tải đặt giữa robot |
| Mô hình chưa kịp có | quay chế độ tay + nhận diện bằng ảnh: `training/test_model.py --source thu_muc_anh/` |
