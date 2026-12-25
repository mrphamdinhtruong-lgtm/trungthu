# Mô hình nhận diện trạm

- `best.onnx` + `best.metadata.json`: YOLO11n, ảnh 416, 3 lớp `tram_1`, `tram_2`, `tram_3`
  (khung quanh chữ số in trên trụ trạm). Chạy trên Pi bằng onnxruntime, không cần torch.
- `robot/config.py`: `MODEL_PATH = "models/best.onnx"`.
- Thử trên Pi (camera): `python training/test_model.py` (ROBOT MENU mục 12).
- Kiểm tra file: `python training/export_model.py --check models/best.onnx`.
- Phiên bản **tram3_v4_best** (dữ liệu dự án Roboflow "ROBOT PI"):
  - Ảnh đã gán nhãn tay (khoảng 5.000 ảnh, 2 đợt), chia theo đoạn video, không trộn khung liền kề giữa các tập.
  - Thêm 1.430 khung tự gán nhãn từ 9 video chưa gán (mỗi video chỉ có 1 trụ, lớp biết trước). Khung lấy từ
    mô hình v3; khung trụ ở gần mà v3 bỏ sót thì thu nhỏ ảnh rồi chạy lại, hoặc nội suy theo các khung liền kề
    trong video. Đã soát bằng mắt trên ảnh mẫu.
  - Train tiếp từ v3: 3.519 ảnh train, 518 ảnh val.
- Đồ thị huấn luyện cho báo cáo: `docs/img/yolo/`.
- So sánh v3 và v4 (ngưỡng trạm 1 = 0,30, trạm 2 và 3 = 0,45):

  | Tập kiểm tra | v3 | v4 |
  |---|---|---|
  | Ảnh gán tay, cuối các video (237 ảnh): tram_1 / tram_2 / tram_3 | 42/42, 21/21, 163/186 | 42/42, 21/21, 172/186 |
  | Ảnh tự gán, trụ đứng trên sàn, nhiều ảnh trụ ở gần (281 ảnh) | 61 %, 65 %, 71 % | 100 %, 100 %, 100 % |
  | Trụ 2 rất gần, v3 không tìm được khung (162 khung, không có nhãn) | 7 % | 99 % |

- Lưu ý:
  - Hai tập dưới cắt từ cùng video với ảnh train nên số liệu lạc quan; cần kiểm tra thật bằng camera robot.
  - v4 nhầm số 3 thành số 2 trên 8 khung liên tiếp của hộp carton số 3 kiểu cũ đặt dưới sàn; trụ giấy không bị nhầm.
