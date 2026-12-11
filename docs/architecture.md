# Kiến trúc Phần mềm Điều khiển EEZYbotARM Mk2

Tài liệu này mô tả kiến trúc hoàn chỉnh đã được triển khai qua các giai đoạn (Phases 1–7) của hệ thống điều khiển cánh tay robot **EEZYbotARM Mk2**.

---

## 1. Nguyên tắc thiết kế cốt lõi

1. **Phân tầng độc lập & ghép nối thấp:** Thay đổi ở một tầng (ví dụ giao diện PySide6, thuật toán IK, lập lịch quỹ đạo hay giao thức Serial) không phá vỡ các tầng còn lại.
2. **Tuân thủ ranh giới phụ thuộc (Dependency Boundaries):** Được kiểm chứng tự động bằng AST trong bộ kiểm thử (`pytest`).
3. **Cấu hình hóa hoàn toàn (Zero Hardcode):** Toàn bộ thông số hình học ABB IRB460, giới hạn đơn khớp và tương đối, ánh xạ servo/PCA9685, tốc độ/gia tốc, bước jog, truyền thông và màu sắc/mesh 3D đều nằm trong JSON profile (`configs/profiles/*.json`).
4. **An toàn nhiều lớp:**
   - Không tự động kết nối và không tự di chuyển về Home khi khởi động.
   - Bắt buộc **Arm** tường minh trước khi gửi lệnh tới phần cứng.
   - Khóa điều khiển Cartesian trên phần cứng thật khi `calibration_status != "calibrated"`.
   - Khóa đổi/áp dụng profile khi `is_moving == True`.
   - Nút **STOP** ưu tiên cao dừng nội suy ngay và **giữ xung PWM** (tránh rơi tay robot); `DISABLE_PWM` là lệnh opt-in tách biệt.
   - Khi mất kết nối Serial đột ngột, xóa sạch hàng đợi lệnh và **không tự chạy lại** khi kết nối lại.
5. **Mã nguồn sạch & giải thích ngoài:** Toàn bộ tệp `.py` không chứa comment `#` và không chứa docstring; các tệp `.ino`, `.qss` và `run.ps1` không chứa comment. Giải thích chi tiết từng giai đoạn được lưu bằng tiếng Việt tại `docs/code_explanations/*.txt`.

---

## 2. Sơ đồ phân tầng & Danh mục Module đã triển khai

| Tầng | Gói / Thư mục | Thành phần & Lớp chính | Phụ thuộc hợp lệ |
|---|---|---|---|
| **Presentation (GUI)** | `gui/` | `MainWindow` (`gui/main_window.py`), `theme.qss`, `SafetyBanner`, `JointSliderWidget`, `CoordinateFrameDialog`, 7 panels (`DashboardPanel`, `JointControlPanel`, `CartesianControlPanel`, `CalibrationPanel`, `ConfigPanel`, `SimulationPanel`, `LogsPanel`) | `PySide6`, `app.application`, `src.visualization`, `src.domain` (read-only), `src.control` (result/checks constants), `src.utils.logger` |
| **Visualization** | `src/visualization/` | `SceneBuilder`, `RobotSceneData`, `LinkPrimitive`, `JointPrimitive`, `FrameAxesPrimitive`, `MeshSpec` (`scene_builder.py`); `RobotVisualizerWidget` (`robot_visualizer.py` với `pyvistaqt` + fallback `matplotlib`) | `PySide6`, `pyvista`/`pyvistaqt`, `matplotlib`, `src.domain`, `src.kinematics` (read-only), `src.motion` |
| **Application** | `app/` | `main.py` (`get_project_root`, `run_self_check`, `launch_gui`, `--check`), `RobotApplication` (`application.py`), `ApplicationController` (`controllers/app_controller.py`) | `src.control`, `src.configuration`, `src.domain`, `src.kinematics`, `src.motion`, `src.hardware`, `src.utils` |
| **Control** | `src/control/` | `JointController` (`JointMoveResult`), `GripperController` (`GripperMoveResult`), `CalibrationService` (`REQUIRED_CALIBRATION_CHECKS`), `CartesianController` (`CartesianPreviewResult`, `CartesianMoveResult`) | `src.configuration`, `src.domain`, `src.kinematics`, `src.motion`, `src.hardware.hardware_interface`, `src.utils` |
| **Motion Planning** | `src/motion/` | `Trajectory`, `TrajectoryWaypoint` (`trajectory.py`); `MotionInterpolator` (`interpolation.py` — `linear` & `trapezoidal`); `MotionValidator` (`motion_validator.py`) | `src.domain`, `src.utils` |
| **Kinematics** | `src/kinematics/` | `ForwardKinematics` / `FKResult` (`forward_kinematics.py`); `InverseKinematics` / `IKSolution` (`inverse_kinematics.py` — giải tích + tinh chỉnh `scipy`); `WorkspaceAnalyzer` / `WorkspacePoint` / `WorkspaceSummary` (`workspace.py`) | `src.domain`, `src.utils`, `numpy`, `scipy` |
| **Domain** | `src/domain/` | `RobotGeometry` (`geometry.py`), `RobotModel` (`robot_model.py`), `RobotState` / `ControlMode` (`robot_state.py`), `JointConstraints` / `JointLimit` (`constraints.py`), `ServoMapper` (`servo_mapping.py`) | `src.configuration.models`, `src.utils` |
| **Configuration** | `src/configuration/` | `models.py` (`CANONICAL_JOINTS`, `KINEMATIC_JOINTS`, `CALIBRATION_STATUSES`, `RobotProfile`, `AppConfig`, `JointPreset`, ...), `ConfigValidator` / `WorkspaceChangeReport` (`config_validator.py`), `ConfigManager` (`config_manager.py`), `PresetManager` (`preset_manager.py`) | `jsonschema`, `src.domain.constraints` (trong `PresetManager`), `src.utils` |
| **Hardware** | `src/hardware/` | `HardwareInterface` / `HardwareResponse` / `HardwareStatusSnapshot` / `ConnectionState` / `CommandStatus` (`hardware_interface.py`); `protocol.py` (`MAX_PACKET_BYTES = 256`, `ProtocolCommand`, encode/decode/validate); `SerialManager` / `SerialPortInfo` (`serial_manager.py`); `SerialHardware` (`serial_hardware.py`); `MockHardware` (`mock_hardware.py`) | `pyserial`, `src.utils` |
| **Utilities** | `src/utils/` | Cây ngoại lệ `RobotAppError` (`exceptions.py`), hệ thống log `setup_logging` / `close_logging` / `EventBusLogHandler` / `LogRecordEvent` (`logger.py`) | Thư viện chuẩn Python |
| **Firmware** | `firmware/arduino_controller/` | `arduino_controller.ino` (Arduino Uno R3 + `Wire.h` + `Adafruit_PWMServoDriver.h`), đặc tả `protocol_spec.md` | Arduino Core, PCA9685 |

---

## 3. Luồng dữ liệu & Điều khiển chuẩn

```text
Người dùng (PySide6 GUI - gui/main_window.py & gui/panels/*)
   │  (Signals: Joint / Cartesian / Calibration / Config / E-STOP)
   ▼
ApplicationController (app/controllers/app_controller.py)
   │  ├── ConfigManager & PresetManager <──► configs/app_config.json, configs/profiles/*.json, data/presets/*.json
   │  │      (Khóa chuyển profile khi is_moving=True; tái tạo đồng bộ FK/IK/Workspace/Validator khi đổi profile)
   │  ├── JointController / GripperController ──────────────────┐
   │  ├── CalibrationService (SET_SERVO_PULSE / DISABLE_PWM) ───┼──► HardwareInterface (ABC)
   │  └── CartesianController ──► WorkspaceAnalyzer             │      ├── MockHardware (Offline / Tests)
   │                              ├──► InverseKinematics        │      └── SerialHardware ──► SerialManager
   │                              ├──► MotionInterpolator       │             │ (JSON Lines <= 256B, 115200 bps)
   │                              └──► MotionValidator ─────────┘             ▼
   │                                                                   Arduino Uno R3 + PCA9685
   ▼
RobotState & ForwardKinematics (chỉ đọc)
   ├──► GUI Panels (Dashboard hiển thị "Giá trị ước tính theo lệnh", Sliders, SafetyBanner)
   └──► SceneBuilder ──► RobotVisualizerWidget (PyVista 3D hoặc Matplotlib 3D fallback)
```

---

## 4. Hợp đồng & Giao diện công khai giữa các tầng

1. **`HardwareInterface` (`src/hardware/hardware_interface.py`):**
   - Hợp đồng chung cho `MockHardware` và `SerialHardware`: `connect()`, `disconnect()`, `is_connected()`, `get_status()`, `arm()`, `disarm()`, `is_armed()`, `send_joint_targets()`, `send_servo_pulse()`, `emergency_stop()`, `clear_emergency_stop()`, `ping()`.
   - Mọi lệnh gửi xung/góc đều bắt buộc `is_connected() and is_armed() and not is_estopped`; riêng `emergency_stop()` luôn thực thi ngay bất kể trạng thái Arm.
2. **Giao thức Serial JSON Lines (`src/hardware/protocol.py` & `firmware/arduino_controller/protocol_spec.md`):**
   - Các lệnh chuẩn: `PING`, `GET_STATUS`, `MOVE_JOINT`, `SET_SERVO_PULSE`, `STOP`, `DISABLE_PWM`, `CONFIG_SERVO`.
   - Gói tin UTF-8 kết thúc bởi `\n`, tối đa `256` bytes (`MAX_PACKET_BYTES`), từ chối `NaN`/`Infinity`.
   - Trạng thái phản hồi (`CommandStatus`): `ACCEPTED`, `RUNNING`, `COMPLETED`, `REJECTED`, `ERROR`, `STOPPED`.
3. **Động học & Mô phỏng (`src/kinematics/`, `src/visualization/`):**
   - `ForwardKinematics.compute()` trả về `FKResult` gồm toàn bộ tọa độ các nút cơ cấu song song ABB IRB460 (`base_pivot_mm`, `shoulder_pivot_mm`, `elbow_joint_mm`, `rear_lever_tip_mm`, `parallel_anchor_mm`, `wrist_position_mm`, `tcp_position_mm`) và `link_segments`, giúp `SceneBuilder` dựng hình 3D chính xác hoàn toàn đồng bộ với số đo dùng cho FK/IK.
4. **Hàng rào trạng thái `RobotState` (`src/domain/robot_state.py`):**
   - Phân tách tường minh `requested_cartesian`, `calculated_target_joints`, `commanded_joints`, `estimated_joints`, `estimated_cartesian` với `measured_joints=None`, `measured_cartesian=None`, `has_position_feedback=False` (`position_source_label == "estimated_from_command"`).
5. **Nhật ký qua Event Bus (`src/utils/logger.py`):**
   - `EventBusLogHandler` phát `LogRecordEvent` tới `LogsPanel` thông qua Qt Signal bridge (`_LogSignalBridge`) để đảm bảo an toàn luồng mà không làm `src/utils/` phụ thuộc PySide6.

---

## 5. Các quyết định thiết kế quan trọng & Lý do

- **Ranh giới phụ thuộc được kiểm tra tự động:**
  - `src/domain/`, `src/kinematics/`, `src/motion/` không bao giờ import `PySide6`, `serial`, `gui`, `pyvista`, `pyvistaqt`.
  - `src/hardware/` không import `PySide6`, `gui`, `kinematics`, `pyvista`, `pyvistaqt`.
  - `src/control/` và `app/` không import `PySide6`, `pyvista`, `pyvistaqt`, `serial` trực tiếp.
  - `gui/` và `src/visualization/` không import `serial` và không tự tính FK/IK/PWM.
- **Bộ đệm tĩnh trên Arduino Uno (`2 KB SRAM`):** Firmware dùng `char rxBuffer[256]` và bộ phân tích C-string thuần, tuyệt đối không dùng lớp `String` để tránh phân mảnh bộ nhớ heap.
- **Dự phòng hiển thị 3D (`RobotVisualizerWidget`):** Tự động dùng `PyVistaQt` (`QtInteractor`) trên desktop có OpenGL và chuyển sang `Matplotlib 3D` (`FigureCanvasQTAgg`) khi `QT_QPA_PLATFORM=offscreen` hoặc môi trường thiếu OpenGL/VTK.
- **Tách riêng thông số chưa đo & STL (`provisional`):** Đảm bảo dự án có thể chạy, mô phỏng và kiểm thử đầy đủ ngay trên phần mềm mà vẫn ngăn chặn vận hành Cartesian mù trên phần cứng thật cho tới khi hiệu chuẩn xong.
