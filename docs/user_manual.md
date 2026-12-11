# Hướng dẫn Sử dụng Phần mềm Điều khiển EEZYbotARM Mk2

> **Lưu ý về trạng thái kiểm chứng:** Ứng dụng Desktop PySide6, động học FK/IK, lập kế hoạch quỹ đạo, mô phỏng 3D và giao thức Serial đã được kiểm chứng qua **mô phỏng ngoại tuyến (`Offline Mock`) và bộ kiểm thử tự động (`pytest`)**. **Phần cứng thật (Arduino Uno R3 + PCA9685 + servo vật lý) hiện chưa được kết nối và chưa kiểm chứng thực tế.**

---

## 1. Khởi động ứng dụng

Đảm bảo bạn đã tạo môi trường ảo `.venv` và cài đặt thư viện trong `requirements.txt` (xem mục Cài đặt trong [README.md](../README.md)).

### Chạy giao diện Desktop (PySide6)
Tại thư mục gốc dự án trong PowerShell:
```powershell
.\run.ps1
```
Hoặc gọi trực tiếp Python trong `.venv`:
```powershell
.venv\Scripts\python.exe -m app.main
```

### Chạy tự kiểm tra nền tảng (Offline Safe Mode, không mở GUI)
```powershell
.venv\Scripts\python.exe -m app.main --check
```
Hoặc:
```powershell
.\run.ps1 --check
```
Lệnh `--check` kiểm tra sự tồn tại các thư mục bắt buộc, khởi tạo log tại `data/logs/eezybotarm_boot.log` và nạp các module lõi ở chế độ an toàn ngoại tuyến (`hardware_auto_connect=False`, `auto_home_on_startup=False`).

---

## 2. Thanh điều khiển trên cùng & Dải trạng thái an toàn (`SafetyBanner`)

Ngay khi mở cửa sổ chính, ứng dụng **không tự động kết nối phần cứng** và **không tự động di chuyển về Home**.

### 2.1. Thanh công cụ trên cùng (luôn hiển thị ở mọi tab)
- **Chế độ:**
  - `Mô phỏng ngoại tuyến (Offline Mock)`: dùng `MockHardware` nội bộ để thử nghiệm toàn bộ quy trình kết nối, Arm/Disarm, Joint, Cartesian, Calibration và E-STOP mà không cần mạch Arduino.
  - `Phần cứng thật (Serial COM)`: giao tiếp với Arduino Uno R3 qua cổng Serial/USB.
- **Cổng COM / Làm mới / Baud:** Chọn cổng Serial (mặc định tốc độ baud `115200`), chỉ kích hoạt khi chọn chế độ `Phần cứng thật (Serial COM)`.
- **Kết nối / Ngắt kết nối:** Mở hoặc đóng kết nối với `MockHardware` hoặc `SerialHardware`. Sau khi kết nối thành công, robot luôn ở trạng thái **CHƯA ARM (Disarmed)**.
- **Arm Robot / Disarm Robot:** Nút xác nhận tường minh cho phép gửi lệnh chuyển động hoặc thử xung servo xuống phần cứng. Không thể Arm khi chưa kết nối hoặc khi E-STOP đang kích hoạt.
- **Profile:** Hiển thị tên profile đang kích hoạt (mặc định `EEZYbotARM_Mk2_Default`).
- **Đặt lại E-STOP** và **DỪNG KHẨN CẤP (STOP):** Nút STOP màu đỏ nổi bật luôn sẵn sàng bấm bất cứ lúc nào.

### 2.2. Dải trạng thái an toàn (`SafetyBanner`)
Hiển thị 4 huy hiệu trực quan:
1. Trạng thái & chế độ kết nối (`Chưa kết nối` / `Offline Mock` / `Phần cứng thật (COMx)`).
2. Trạng thái kích hoạt (`CHƯA ARM (Disarmed)` / `ĐÃ ARM (Cho phép xuất lệnh)`).
3. Trạng thái hiệu chuẩn (`Chưa hiệu chuẩn (provisional)` / `Đang hiệu chuẩn` / `Đã hiệu chuẩn (calibrated)`).
4. Trạng thái E-STOP (`E-STOP: Sẵn sàng` hoặc nền đỏ cảnh báo `CẢNH BÁO: DỪNG KHẨN CẤP (E-STOP)`).

---

## 3. Hướng dẫn từng tab chức năng

Cửa sổ chính chia làm hai vùng: bên trái là **7 tab điều khiển**, bên phải là **khung Mô phỏng 3D trực tiếp** hiển thị tư thế hiện tại và dòng đọc `TCP ước tính theo lệnh`.

### Tab 1: Tổng quan (`Dashboard`)
- Xem trạng thái hệ thống: chế độ kết nối, cổng COM / baudrate, chế độ điều khiển (`JOINT` / `CARTESIAN` / `CALIBRATION`), profile, trạng thái di chuyển, Arm và E-STOP.
- Theo dõi tọa độ TCP và góc khớp dưới tiêu đề **"Giá trị ước tính theo lệnh (chưa có encoder)"** — nhắc rõ hệ servo RC vòng hở không có phản hồi vị trí vật lý.
- Nhấn **Kiểm tra kết nối (PING)** để kiểm tra phản hồi phần cứng khi đang kết nối.
- Nhấn **Xem hệ trục tọa độ chuẩn** để mở hộp thoại `CoordinateFrameDialog` minh họa gốc `(0,0,0)`, trục `+X/+Y/+Z`, quy tắc góc khớp và độ lệch TCP.

### Tab 2: Điều khiển khớp (`Joint Control`)
- Chọn **Bước nhảy (deg)** (mặc định `1.0°`, `5.0°`, `10.0°`) và **Tốc độ (độ/s)**.
- Điều chỉnh từng khớp động học chính: **Khớp Đế (`Base - J1`)**, **Khớp Vai (`Shoulder - J2`)**, **Khớp Khuỷu (`Elbow - J3`)** bằng thanh trượt, ô nhập số, nút `+`/`-` theo bước nhảy, hoặc nhấn **Chạy đồng thời 3 khớp**.
- Nhãn **Ràng buộc cơ khí tương đối (Elbow - Shoulder)** hiển thị khoảng cho phép nhằm bảo vệ cơ cấu liên kết song song.
- Nhấn **Về vị trí Home**: hệ thống hiển thị hộp thoại xác nhận trước khi thực hiện (`move_to_home(confirmed=True)`).
- **Cơ cấu đầu kẹp độc lập (Gripper):** điều khiển bằng thanh trượt, nút `+`/`-`, hoặc nút nhanh **Mở kẹp** / **Đóng kẹp** (không làm thay đổi tọa độ XYZ của cổ tay).
- **Quản lý tư thế mẫu (Presets):** nhập tên vào ô `Tên preset mới...` → nhấn **Lưu tư thế hiện tại**; chọn từ danh sách → nhấn **Chạy Preset** hoặc **Xóa Preset**. Mọi preset được kiểm tra hợp lệ theo `JointConstraints` của profile hiện tại trước khi chạy và lưu tại `data/presets/<profile_name>.json`.

### Tab 3: Điều khiển tọa độ (`Cartesian Control`)
- Nhập tọa độ mục tiêu **X, Y, Z (mm)** và **Hệ số tốc độ (0.1 - 1.0)** (hoặc nhấn **Lấy tọa độ ước tính hiện tại** để nạp nhanh vị trí hiện tại).
- Nhấn **Xem hệ trục tọa độ** để kiểm tra chiều trục trước khi chạy.
- Nhấn **Xem trước (Preview):** Giải động học ngược (IK), nội suy và kiểm tra quỹ đạo mà **không gửi lệnh xuống phần cứng**; hiển thị nghiệm góc khớp, sai số vị trí (mm), số điểm mẫu, thời gian ước tính và vẽ đường quỹ đạo xem trước lên khung 3D.
- Nhấn **Di chuyển (MOVE)** hoặc dùng cụm **Dịch chuyển từng bước Descartes (Cartesian Jog)** (`X -`, `X +`, `Y -`, `Y +`, `Z -`, `Z +`):
  - Khi chưa kết nối hoặc dùng **Offline Mock**: cập nhật mô phỏng 3D (và lịch sử `MockHardware` nếu đang kết nối & Arm).
  - Khi kết nối **Phần cứng thật (Serial COM)**: hệ thống **bắt buộc** profile phải ở trạng thái `calibrated` và phần cứng đang **Arm**; nếu profile đang là `provisional` hoặc `in_progress`, phần mềm sẽ khóa và từ chối thực thi (`SafetyViolationError`).

### Tab 4: Hiệu chuẩn (`Calibration`)
- **Thử xung PWM trực tiếp cho Servo:** Chỉ kích hoạt nút **Gửi xung thử nghiệm** khi đã kết nối, đã **Arm** và không E-STOP. Cho phép gửi xung trong `[500, 2500] us` tới kênh PCA9685 đã chọn, hoặc dùng **Tắt xung PWM kênh này** (`DISABLE_PWM`).
- **Thông số hiệu chuẩn khớp & servo:** Chỉnh `Zero offset`, `Direction (+1/-1)`, `Min/Max/Home angle`, `Min/Max/Neutral pulse`.
- **Hiệu chuẩn nhanh kích thước hình học (mm):** Chỉnh `base_height`, `link1`, `link2`, `rear_lever`, `parallel`, `wrist_horizontal_offset` và `TCP Offset X/Y/Z`.
- Nhấn **Lưu thông số hiệu chuẩn vào Profile** để ghi và áp dụng vào profile (chuyển trạng thái thành `in_progress`).
- Tích đủ 4 hộp kiểm xác nhận và nhấn **Xác nhận hoàn tất hiệu chuẩn (Đánh dấu calibrated)** để mở khóa điều khiển Cartesian phần cứng thật.
- Xem quy trình đầy đủ tại [docs/calibration.md](calibration.md).

### Tab 5: Cấu hình robot (`Config`)
Quản lý nhiều profile JSON trong `configs/profiles/` mà không cần sửa mã nguồn:
- Chọn profile trong danh sách và nhấn **Tải profile** để chuyển đổi.
- Chỉnh sửa 4 nhóm thông số:
  1. **Hình học cơ cấu IRB460 (`Geometry`)** và **TCP X/Y/Z**
  2. **Giới hạn khớp & Ràng buộc tương đối** (`min`, `max`, `home`, `offset`, `direction`, `max_speed`, `max_accel`, `enabled`, `Elbow - Shoulder Min/Max`)
  3. **Ánh xạ Servo & PCA9685** (`channel`, `I2C address`, `PWM Hz`, `pulse min/max/neutral`, `angle min/max`, `direction`, `offset`)
  4. **Đầu kẹp, Chuyển động (`linear` / `trapezoidal`, `update_rate_hz`, bước jog) & Truyền thông (`port`, `baudrate`, `timeout`)**
- Các nút thao tác: **Lưu**, **Lưu thành**, **Nhân bản**, **Xóa**, **Nhập JSON**, **Xuất JSON**, **Khôi phục mặc định**, **Khôi phục bản trước**, **Kiểm tra (Validate)** (kiểm tra JSON Schema + quy tắc nghiệp vụ + cảnh báo biến động vùng làm việc), **Áp dụng (Apply)**.
- **Khóa an toàn khi đang chạy:** Nút **Áp dụng (Apply)** và thao tác chuyển/khôi phục profile bị từ chối khi robot đang chuyển động (`is_moving=True`).

### Tab 6: Mô phỏng 3D (`Simulation`)
- Chọn góc nhìn nhanh: **Góc nghiêng 3D** (`isometric`), **Nhìn từ trên (Top)**, **Chính diện (Front)**, **Cạnh bên (Side)**, hoặc **Đặt lại Camera**.
- Bật/tắt các lớp hiển thị trên khung 3D:
  - Hệ trục tọa độ gốc (`Base`) và đầu công tác (`TCP`)
  - Vùng làm việc (`Workspace`) — có thể chỉnh bước lấy mẫu (độ) và nhấn **Tính lại vùng làm việc**
  - Đường quỹ đạo xem trước (`Trajectory Preview`)
  - Mô hình STL CAD trong `assets/meshes/` (nếu đã bổ sung)
- Mục **Trạng thái mô hình 3D & Tệp STL** hiển thị backend đang dùng (`pyvista` hoặc `matplotlib` tự động dự phòng khi môi trường không có OpenGL/VTK hoặc chạy offscreen) cùng danh sách các tệp `.stl` đã nạp hoặc còn thiếu.

### Tab 7: Nhật ký (`Logs`)
- Hiển thị log thời gian thực từ `EventBusLogHandler` (an toàn luồng qua Qt Signal).
- Lọc theo mức độ: `Tất cả`, `DEBUG`, `INFO`, `WARNING`, `ERROR`, `CRITICAL`, hoặc nhấn **Xóa nhật ký hiển thị**.
- File log xoay vòng lưu tại `data/logs/eezybotarm.log`.

---

## 4. Quy trình Dừng khẩn cấp (E-STOP) & Đặt lại

1. Khi có sự cố hoặc chuyển động bất thường, nhấn ngay nút đỏ **DỪNG KHẨN CẤP (STOP)** ở góc trên bên phải (và cắt công tắc nguồn vật lý nếu lỗi điện/cơ khí):
   - Phần mềm hủy quỹ đạo đang chạy, xóa hàng đợi lệnh, đặt `is_estopped=True`, `is_armed=False`, gửi lệnh `STOP` ưu tiên xuống Arduino.
   - Firmware Arduino dừng nội suy ngay và **giữ nguyên xung PWM hiện tại** để tránh rơi cánh tay.
2. Sau khi đã kiểm tra cơ khí, dây nguồn và giải quyết nguyên nhân, nhấn **Đặt lại E-STOP**:
   - Hệ thống xóa cờ `is_estopped`, nhưng **vẫn giữ ở trạng thái Disarmed** (`is_armed=False`) để tránh bất ngờ.
   - Bạn phải tự kiểm tra và nhấn lại **Arm Robot** trước khi tiếp tục gửi lệnh.

---

## 5. Xử lý sự cố thường gặp (Troubleshooting)

| Hiện tượng / Lỗi | Nguyên nhân phổ biến | Cách khắc phục |
|---|---|---|
| **Servo bị rung giật (jitter), Arduino tự reset khi chạy** | Cấp nguồn servo từ chân `5V` của Arduino hoặc nguồn ngoài yếu/sụt áp, thiếu tụ lọc hoặc quên nối chung `GND`. | Dùng bộ nguồn ngoài **5–6V ≥ 3A** cấp riêng vào chân `V+` của PCA9685, lắp tụ hóa **470–1000 µF** sát `V+`/`GND` và nối chung **Common GND** giữa Arduino, PCA9685 và nguồn ngoài. |
| **Mất kết nối cổng Serial / rút nhầm cáp USB giữa chừng** | Lỏng cáp USB hoặc sụt nguồn. | Firmware Arduino kích hoạt **Watchdog timeout (5000 ms)**, dừng nội suy và giữ PWM. Phía Python `SerialManager` lập tức xóa sạch hàng đợi lệnh, chuyển về `DISCONNECTED` và `Disarmed`. **Hệ thống tuyệt đối không tự chạy lại các lệnh cũ khi kết nối lại.** Kiểm tra cáp, chọn **Làm mới** và kết nối lại thủ công. |
| **Bấm `Di chuyển (MOVE)` trên tab Tọa độ bị báo lỗi từ chối ở phần cứng thật** | Profile hiện tại đang ở trạng thái `provisional` hoặc `in_progress`, hoặc chưa **Arm Robot**. | Hoàn tất quy trình đo đạc & hiệu chuẩn ở tab **Hiệu chuẩn**, xác nhận đủ 4 mục kiểm tra để chuyển profile thành `calibrated`, sau đó **Arm Robot**. |
| **Khung 3D hiển thị `Matplotlib 3D` thay vì `PyVista 3D`** | Máy thiếu OpenGL/VTK phù hợp hoặc biến môi trường `QT_QPA_PLATFORM=offscreen`. | Đây là cơ chế dự phòng tự động của `RobotVisualizerWidget` để ứng dụng luôn hoạt động ổn định; không ảnh hưởng đến tính toán FK/IK hay điều khiển. |
| **Lỗi `Invalid profile` hoặc không tìm thấy file khi khởi động** | Tệp JSON trong `configs/profiles/` bị sửa sai cú pháp hoặc thiếu trường theo schema. | Chạy `.venv\Scripts\python.exe -m app.main --check` hoặc dùng nút **Khôi phục bản trước** / **Khôi phục mặc định** trong tab **Cấu hình robot**. |
| **Nút `Áp dụng (Apply)` cấu hình bị từ chối** | Robot đang ở trạng thái chuyển động (`is_moving=True`). | Chờ chuyển động hoàn tất hoặc nhấn **DỪNG KHẨN CẤP (STOP)** trước khi đổi/áp dụng profile. |
