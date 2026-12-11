# EEZYbotARM Mk2 Control Application

Ứng dụng Desktop mã nguồn mở viết bằng **Python + PySide6** kết hợp **Mô phỏng 3D (PyVista / Matplotlib 3D)** và firmware **Arduino Uno R3 + PCA9685** để điều khiển cánh tay robot **EEZYbotARM Mk2** (cơ cấu liên kết song song kiểu ABB IRB460) theo kiến trúc phân tầng, cấu hình hóa bằng JSON và an toàn nhiều lớp.

> **Trạng thái kiểm chứng hiện tại:**
> - **Kiểm chứng Mô phỏng / Offline / Tự động (`pytest` + `MockHardware` + Offscreen GUI):** **ĐÃ XÁC MINH** (xem chi tiết tại [PROJECT_STATUS.md](PROJECT_STATUS.md)).
> - **Kiểm chứng Phần cứng thật (Arduino Uno R3 + PCA9685 + Servo thật):** **CHƯA KIỂM CHỨNG (Pending)** — chưa kết nối mạch thật và chưa nạp firmware lên bo mạch thực tế.

---

## 1. Tính năng đã triển khai (Phases 1–8)

- **Giao diện Desktop tiếng Việt 100% (`gui/`):**
  - Thanh kết nối trên cùng cố định (Offline Mock / Serial COM, làm mới cổng, baudrate, Kết nối/Ngắt kết nối, Arm/Disarm, Profile badge, **Đặt lại E-STOP**, **DỪNG KHẨN CẤP (STOP)**) và dải trạng thái an toàn `SafetyBanner`.
  - 7 tab chức năng: **Tổng quan**, **Điều khiển khớp**, **Điều khiển tọa độ**, **Hiệu chuẩn**, **Cấu hình robot**, **Mô phỏng 3D**, **Nhật ký** + khung **Mô phỏng 3D trực tiếp** hiển thị đồng thời.
- **Động học & Lập kế hoạch chuyển động (`src/kinematics/`, `src/motion/`):**
  - Động học thuận (`ForwardKinematics`) mô hình hóa đầy đủ cơ cấu song song ABB IRB460 và offset cổ tay/TCP.
  - Động học nghịch (`InverseKinematics`) kết hợp giải tích + tinh chỉnh số `scipy`, phát hiện điểm kỳ dị (`SingularityError`), ngoài tầm với (`UnreachableTargetError`), vi phạm giới hạn khớp (`JointLimitError`) và chọn nghiệm gần tư thế hiện tại nhất.
  - Lấy mẫu vùng làm việc (`WorkspaceAnalyzer`), nội suy đồng bộ nhiều khớp `linear` / `trapezoidal` (`MotionInterpolator`) và kiểm tra an toàn quỹ đạo (`MotionValidator`).
- **Điều khiển & Hiệu chuẩn (`src/control/`, `app/`):**
  - `JointController` & `GripperController` (Gripper là cơ cấu độc lập, không ảnh hưởng tọa độ XYZ), hỗ trợ Home có xác nhận và quản lý Presets.
  - `CartesianController` hỗ trợ **Xem trước (Preview)** quỹ đạo 3D, **MOVE** và **Cartesian Jog**, tự động khóa điều khiển Cartesian trên phần cứng thật khi profile chưa đạt trạng thái `calibrated`.
  - `CalibrationService` hỗ trợ thử xung PWM trực tiếp `[500, 2500] us`, lệnh tắt PWM tường minh `DISABLE_PWM`, hiệu chuẩn góc/xung/hình học và xác nhận checklist 4 bước để đánh dấu `"calibrated"`.
- **Quản lý cấu hình nhiều Profile (`src/configuration/`):**
  - Validate qua JSON Schema (`configs/config_schema.json`) + quy tắc nghiệp vụ, tạo/nhân bản/xóa/chuyển/nhập/xuất JSON, tự động sao lưu, khôi phục bản trước/mặc định, cảnh báo biến động vùng làm việc và khóa chuyển profile khi robot đang di chuyển.
- **Giao tiếp Serial & Firmware Arduino (`src/hardware/`, `firmware/`):**
  - Giao thức JSON Lines (`MAX_PACKET_BYTES = 256`), `SerialManager` không tự chạy lại lệnh cũ khi mất kết nối, `MockHardware` phục vụ kiểm thử ngoại tuyến, và firmware `arduino_controller.ino` dùng `rxBuffer[256]` tĩnh (không dùng `String`), giới hạn cứng PWM, nội suy không chặn và watchdog 5000 ms.

---

## 2. Cấu trúc thư mục dự án

```text
ccch/
├── app/                        # Điểm vào ứng dụng (--check / GUI), DI RobotApplication, ApplicationController
├── assets/
│   ├── icons/                  # Tài nguyên biểu tượng (tùy chọn)
│   └── meshes/                 # Nơi bổ sung các tệp CAD/STL rời của EEZYbotARM Mk2
├── configs/
│   ├── app_config.json         # Cấu hình khởi động & profile đang kích hoạt
│   ├── config_schema.json      # JSON Schema (Draft 2020-12) kiểm tra profile
│   └── profiles/               # Các JSON profile (mặc định EEZYbotARM_Mk2_Default.json - provisional)
├── data/
│   ├── logs/                   # Nhật ký xoay vòng (eezybotarm.log, eezybotarm_boot.log)
│   └── presets/                # Tư thế mẫu (Presets) lưu theo từng profile
├── docs/
│   ├── architecture.md         # Tài liệu kiến trúc phần mềm đầy đủ
│   ├── calibration.md          # Hướng dẫn đo đạc & hiệu chuẩn chi tiết
│   ├── hardware.md             # Sơ đồ đấu nối Arduino + PCA9685 & an toàn điện tử
│   ├── user_manual.md          # Hướng dẫn sử dụng chi tiết giao diện
│   ├── huong_dan_bo_sung_thong_so_va_file_con_thieu.txt
│   ├── nhat_ky_fix_bug.txt     # Nhật ký theo dõi và xử lý lỗi
│   └── code_explanations/      # Tài liệu giải thích mã nguồn tiếng Việt theo từng giai đoạn
├── firmware/
│   └── arduino_controller/     # arduino_controller.ino & protocol_spec.md
├── gui/                        # Giao diện PySide6 tiếng Việt (MainWindow, panels, widgets, theme.qss)
├── src/
│   ├── configuration/          # Models, ConfigValidator, ConfigManager, PresetManager
│   ├── control/                # JointController, GripperController, CartesianController, CalibrationService
│   ├── domain/                 # RobotGeometry, RobotModel, RobotState, JointConstraints, ServoMapper
│   ├── hardware/               # HardwareInterface, protocol, SerialManager, SerialHardware, MockHardware
│   ├── kinematics/             # ForwardKinematics, InverseKinematics, WorkspaceAnalyzer
│   ├── motion/                 # Trajectory, MotionInterpolator, MotionValidator
│   ├── utils/                  # Cây ngoại lệ RobotAppError & Logger EventBus
│   └── visualization/          # SceneBuilder & RobotVisualizerWidget (PyVista + Matplotlib 3D fallback)
├── tests/                      # Bộ kiểm thử unit, integration và GUI smoke (pytest)
├── EEZYbotARM_Mk2_Cau_hinh.md
├── Ke_hoach_phan_mem_dieu_khien_EEZYbotARM_Mk2.md
├── PROJECT_STATUS.md
├── requirements.txt
├── pyproject.toml
├── pytest.ini
├── run.ps1
└── LICENSE
```

---

## 3. Cài đặt (Môi trường ảo `.venv` riêng cho dự án)

Yêu cầu **Python 3.11+**. Tại thư mục gốc dự án trên Windows PowerShell:

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install --upgrade pip
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

> Không cài thư viện vào Python toàn cục của máy để tránh xung đột phiên bản giữa các dự án.

---

## 4. Khởi chạy & Kiểm thử

### Mở ứng dụng Desktop (Chế độ an toàn ngoại tuyến lúc khởi động)
```powershell
.\run.ps1
```
Hoặc:
```powershell
.venv\Scripts\python.exe -m app.main
```

### Tự kiểm tra nền tảng (`--check`, không mở GUI, không kết nối phần cứng)
```powershell
.venv\Scripts\python.exe -m app.main --check
```
Hoặc `.\run.ps1 --check`.

### Chạy toàn bộ bộ kiểm thử tự động (`pytest`)
```powershell
.venv\Scripts\python.exe -m pytest -v
```

---

## 5. Tài liệu hướng dẫn

- **Hướng dẫn sử dụng phần mềm:** [docs/user_manual.md](docs/user_manual.md)
- **Hướng dẫn hiệu chuẩn robot & mở khóa Cartesian:** [docs/calibration.md](docs/calibration.md)
- **Hướng dẫn đấu nối phần cứng Arduino Uno R3 + PCA9685:** [docs/hardware.md](docs/hardware.md)
- **Hướng dẫn bổ sung số đo thực tế & tệp CAD/STL còn thiếu:** [docs/huong_dan_bo_sung_thong_so_va_file_con_thieu.txt](docs/huong_dan_bo_sung_thong_so_va_file_con_thieu.txt)
- **Kiến trúc hệ thống (Phases 1–7):** [docs/architecture.md](docs/architecture.md)
- **Đặc tả giao thức Serial JSON Lines:** [firmware/arduino_controller/protocol_spec.md](firmware/arduino_controller/protocol_spec.md)
- **Nhật ký sửa lỗi:** [docs/nhat_ky_fix_bug.txt](docs/nhat_ky_fix_bug.txt)
- **Báo cáo trạng thái dự án:** [PROJECT_STATUS.md](PROJECT_STATUS.md)

---

## 6. Tóm tắt đấu nối phần cứng & Cảnh báo an toàn

1. **Nguồn servo tách biệt:** Không cấp nguồn cho các servo từ chân `5V` của Arduino Uno R3. Luôn dùng bộ nguồn ngoài **5–6V (≥ 3A)** nối vào cầu đấu `V+` của PCA9685 kèm tụ lọc **470–1000 µF**, và **nối chung mass (`Common GND`)** giữa Arduino Uno (`GND`), PCA9685 (`GND`) và nguồn ngoài (`-`). Giao tiếp I2C qua `A4 (SDA)` và `A5 (SCL)`, nguồn logic `5V -> VCC` (xem sơ đồ tại [docs/hardware.md](docs/hardware.md)).
2. **E-STOP phần mềm vs Công tắc ngắt nguồn vật lý:** Lệnh `STOP` trên GUI/firmware dừng nội suy ngay và **giữ nguyên xung PWM hiện tại** để tránh cánh tay rơi tự do dưới trọng lực (lệnh tắt PWM hoàn toàn là `DISABLE_PWM` tách biệt). **Bắt buộc** lắp thêm công tắc dừng khẩn cấp vật lý (thường đóng NC) trên đường `+V` nguồn servo khi thử nghiệm robot thật.
3. **Không cắt PWM đột ngột khi mang tải** và **luôn tháo servo horn** khi dò biên xung PWM lần đầu.
4. **Hệ vòng hở (không encoder):** Mọi tọa độ và góc khớp hiển thị trên phần mềm là **giá trị ước tính theo lệnh**, không phải giá trị đo phản hồi vật lý.
5. **Tách biệt trạng thái kiểm chứng:** Hiện tại phần mềm chỉ mới được kiểm chứng bằng **mô phỏng / `MockHardware` / `pytest`**; việc kiểm chứng trên **phần cứng thật đang chờ thực hiện** sau khi có mạch và số đo thực địa.

---

## 7. Bản quyền

- Mã nguồn phần mềm phát hành theo giấy phép **MIT** ([LICENSE](LICENSE)).
- Thiết kế cơ khí **EEZYbotARM Mk2** thuộc bản quyền của tác giả **daGHIZmo** theo giấy phép **CC-BY-NC** (phi thương mại, ghi công tác giả).
