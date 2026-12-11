# Trạng thái dự án (PROJECT STATUS)

Cập nhật lần cuối: **2026-12-12**  
Giai đoạn hiện tại: **Hoàn thành triển khai phần mềm Phases 1–8 (Kiểm chứng Mô phỏng / Offline đã đạt; Kiểm chứng Phần cứng thật đang chờ)**

---

## 1. Trạng thái hoàn thành các Giai đoạn (Phases 1–8)

- [x] **Phase 1 – Nền tảng kiến trúc, `.venv` & hạ tầng kiểm thử:**
  - Cô lập môi trường `.venv` (Python 3.11.9) với `PySide6 6.12.1`, `pyserial 3.5`, `numpy 2.4.6`, `scipy 1.17.1`, `jsonschema 4.26.0`, `matplotlib 3.11.2`, `pyvista 0.49.3`, `pyvistaqt 0.14.1`, `pytest 9.2.0`.
  - Triển khai `src/utils/exceptions.py`, `src/utils/logger.py`, `src/hardware/hardware_interface.py`, `app/main.py` (`run_self_check`, `--check`), `run.ps1`, `docs/code_explanations/phase1_foundation.txt`.
- [x] **Phase 2 – Quản lý cấu hình JSON nhiều Profile & Mô hình hình học:**
  - Triển khai `configs/app_config.json`, `configs/config_schema.json`, `configs/profiles/EEZYbotARM_Mk2_Default.json` (trạng thái `provisional`).
  - Triển khai `src/configuration/` (`models.py`, `ConfigValidator`, `ConfigManager`, `PresetManager`), `src/domain/` (`RobotGeometry`, `RobotModel`, `RobotState`, `JointConstraints`, `ServoMapper`), `docs/code_explanations/phase2_3_config_domain.txt`.
- [x] **Phase 3 – Điều khiển Khớp, Đầu kẹp, Ánh xạ Servo & Hiệu chuẩn:**
  - Triển khai `src/control/joint_controller.py`, `src/control/gripper_controller.py`, `src/control/calibration_service.py` (kèm quy tắc `REQUIRED_CALIBRATION_CHECKS` và khóa Cartesian thật tới khi `calibrated`).
- [x] **Phase 4 – Giao tiếp Serial & Firmware Arduino Uno R3 + PCA9685:**
  - Triển khai `src/hardware/protocol.py` (JSON Lines `MAX_PACKET_BYTES = 256`), `src/hardware/serial_manager.py` (không tự replay khi mất kết nối), `src/hardware/serial_hardware.py`, `src/hardware/mock_hardware.py`.
  - Triển khai `firmware/arduino_controller/arduino_controller.ino` (`rxBuffer[256]` tĩnh, không `String`, giới hạn cứng 500–2500 µs, nội suy không chặn 20 ms, `STOP` giữ PWM, `DISABLE_PWM` tách biệt, watchdog 5000 ms), `protocol_spec.md`, `docs/hardware.md`, `docs/code_explanations/phase4_hardware_firmware.txt`.
- [x] **Phase 5 – Động học Thuận (FK), Động học Nghịch (IK) & Vùng làm việc (ABB IRB460):**
  - Triển khai `src/kinematics/forward_kinematics.py` (`ForwardKinematics`, `FKResult`), `src/kinematics/inverse_kinematics.py` (`InverseKinematics`, `IKSolution`), `src/kinematics/workspace.py` (`WorkspaceAnalyzer`, `WorkspaceSummary`), `docs/code_explanations/phase5_6_kinematics_motion.txt`.
- [x] **Phase 6 – Lập kế hoạch Quỹ đạo, Điều khiển Cartesian & Tầng Ứng dụng:**
  - Triển khai `src/motion/` (`Trajectory`, `MotionInterpolator`, `MotionValidator`), `src/control/cartesian_controller.py`, `app/controllers/app_controller.py`, `app/application.py` (`RobotApplication`), `docs/code_explanations/phase3_6_control_app.txt`.
- [x] **Phase 7 – Giao diện Desktop PySide6 tiếng Việt & Mô phỏng 3D:**
  - Triển khai `src/visualization/scene_builder.py`, `src/visualization/robot_visualizer.py` (`PyVistaQt` với fallback tự động sang `Matplotlib 3D` trong môi trường offscreen/non-OpenGL).
  - Triển khai `gui/styles/theme.qss`, `gui/widgets/` (`SafetyBanner`, `JointSliderWidget`, `CoordinateFrameDialog`), 7 panels trong `gui/panels/`, `gui/main_window.py`, cập nhật `app/main.py` khởi chạy GUI mặc định và giữ nguyên `--check`, `docs/code_explanations/phase7_gui_visualization.txt`.
- [x] **Phase 8 – Tài liệu hoàn chỉnh, Nhật ký lỗi, Mở rộng kiểm tra chính sách mã & Đồng bộ trạng thái:**
  - Hoàn thiện `docs/calibration.md`, `docs/user_manual.md`, `docs/architecture.md`, `README.md`, `PROJECT_STATUS.md`.
  - Cập nhật `docs/nhat_ky_fix_bug.txt` (`BUG-001`, `BUG-002`) và mở rộng `tests/unit/test_code_policy.py` (kiểm tra zero comment trên `.py`, `run.ps1`, `.ino`, `.qss` và đầy đủ tài liệu bắt buộc).

---

## 2. Kết quả kiểm chứng (Tách biệt Mô phỏng vs Phần cứng thật)

### 2.1. Kiểm chứng Mô phỏng / Offline / Tự động (**ĐÃ XÁC MINH**)

- **Lệnh kiểm tra toàn bộ test suite:** `.venv\Scripts\python.exe -m pytest -v`
  - **Kết quả quan sát:** **108/108 PASSED** (exit code `0`), gồm:
    - Unit tests (`tests/unit/`): chính sách mã sạch & tài liệu (`test_code_policy.py` — 6 tests), nền tảng (`test_phase1_foundation.py` — 5 tests), cấu hình & preset (`test_config.py` — 5 tests), mô hình & trạng thái (`test_geometry_and_model.py` — 4 tests), ánh xạ servo/PCA9685 (`test_servo_mapping.py` — 3 tests), ràng buộc khớp (`test_constraints.py` — 2 tests), hiệu chuẩn (`test_calibration.py` — 2 tests), giao thức Serial (`test_protocol.py` — 40 tests), quản lý Serial giả lập (`test_serial_manager.py` — 8 tests), FK (`test_fk.py` — 4 tests), IK (`test_ik.py` — 5 tests), vùng làm việc (`test_workspace.py` — 2 tests), nội suy & kiểm tra quỹ đạo (`test_motion_planning.py` — 4 tests).
    - Integration tests (`tests/integration/`): quy trình Joint/Gripper (`test_joint_workflow.py` — 3 tests), quy trình Cartesian & khóa chưa hiệu chuẩn (`test_cartesian_workflow.py` — 3 tests), E-STOP & mất kết nối không auto-replay (`test_estop_and_disconnect.py` — 4 tests), khóa đổi profile khi đang di chuyển (`test_profile_switching_safety.py` — 3 tests).
    - GUI Smoke & Visualization tests (`tests/gui/`): `test_gui_smoke.py` — 3 tests (chạy offscreen Qt xác minh khởi động an toàn, chuyển 7 tabs, Joint/Cartesian/Config/CoordinateFrameDialog/E-STOP/Logs, `SceneBuilder`, ranh giới Presentation).
- **Lệnh tự kiểm tra nền tảng:** `.venv\Scripts\python.exe -m app.main --check`
  - **Kết quả quan sát:** `OK | root=D:\VISUAL CODE\ccch | modules=3` (exit code `0`).

### 2.2. Kiểm chứng Phần cứng thật (**CHƯA KIỂM CHỨNG / PENDING**)

- **Trạng thái:** **Pending** — chưa kết nối bo mạch Arduino Uno R3 / PCA9685 / servo thật, chưa biên dịch/nạp `.ino` lên mạch thật, chưa hiệu chuẩn thực địa.
- Các bước thực địa cần thực hiện khi có phần cứng thật được mô tả tại [docs/hardware.md](docs/hardware.md) và [docs/calibration.md](docs/calibration.md).

---

## 3. Giới hạn hiện tại & Hạng mục còn chờ từ phía thực địa

1. **Chưa có số đo cơ khí thực tế và tệp CAD/STL:** Thư mục `assets/meshes/` hiện chưa chứa các tệp `.stl` rời; profile mặc định `EEZYbotARM_Mk2_Default.json` dùng thông số hình học và dải xung tạm thời (`calibration_status = "provisional"`). Bộ mô phỏng 3D hiện dựng mô hình khung động học chính xác theo số đo trong profile và sẽ tự động nạp `.stl` khi người dùng bổ sung theo [docs/huong_dan_bo_sung_thong_so_va_file_con_thieu.txt](docs/huong_dan_bo_sung_thong_so_va_file_con_thieu.txt).
2. **Chưa kiểm chứng trên mạch thật:** Cần đấu nối nguồn ngoài 5–6V (≥ 3A) + tụ lọc 470–1000 µF + Common GND + nút E-STOP vật lý, nạp `arduino_controller.ino`, đo dải xung không tải (tháo servo horn) và đánh dấu profile `"calibrated"` trước khi vận hành Cartesian trên robot thật.
3. **Vận hành vòng hở (Open-loop):** Do servo RC tiêu chuẩn không có encoder phản hồi, mọi tọa độ và góc khớp hiển thị trên giao diện là **giá trị ước tính theo lệnh** (`has_position_feedback = False`).
