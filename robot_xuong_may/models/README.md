# Mô hình nhận diện trạm

- `best.onnx` + `best.metadata.json`: YOLO11n, ảnh 416, 3 lớp `tram_1`, `tram_2`, `tram_3`
  (khung quanh tấm giấy in số trên trụ trạm). Chạy trên Pi bằng onnxruntime, không cần torch.
- `robot/config.py`: `MODEL_PATH = "models/best.onnx"`.
- Thử trên Pi (camera): `python training/test_model.py` (ROBOT MENU mục 12).
- Kiểm tra file: `python training/export_model.py --check models/best.onnx`.
- Dữ liệu: dự án Roboflow "ROBOT PI" (2 đợt gán nhãn, khoảng 5.000 ảnh), chia theo đoạn video
  (7 phần train / 2 phần val / 1 phần test, không trộn khung liền kề giữa các tập).
- Đồ thị huấn luyện cho báo cáo: `docs/img/yolo/`.
