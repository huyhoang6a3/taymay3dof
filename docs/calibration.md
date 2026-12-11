# Hướng dẫn Hiệu chuẩn Robot EEZYbotARM Mk2

> **Trạng thái kiểm chứng hiện tại:** Quy trình hiệu chuẩn đã được kiểm thử **mô phỏng / ngoại tuyến** qua bộ kiểm thử tự động (`pytest` + `MockHardware`). **Phần cứng thật (Arduino Uno R3 + PCA9685 + servo thật) chưa được kết nối và chưa kiểm chứng** — mọi giá trị hình học và xung PWM trong `configs/profiles/EEZYbotARM_Mk2_Default.json` hiện mang trạng thái `provisional` (tạm thời).

Tài liệu này hướng dẫn chi tiết quy trình đo đạc cơ khí, hiệu chuẩn xung PWM servo, thiết lập góc `zero_offset_deg` / chiều quay (`direction`), giới hạn khớp an toàn và xác nhận trạng thái `"calibrated"` để mở khóa điều khiển Cartesian trên phần cứng thật.

---

## 1. Quy tắc an toàn bắt buộc trước khi hiệu chuẩn

1. **Không tự động kết nối và không tự về Home khi khởi động:** Phần mềm luôn mở ở chế độ an toàn ngoại tuyến (`hardware_auto_connect=False`, `auto_home_on_startup=False`). Firmware Arduino chỉ khởi tạo I2C/PCA9685 trong `setup()` và không xuất xung PWM nào cho tới khi nhận lệnh hợp lệ.
2. **Tháo tay đòn servo (servo horn) trong lần thử đầu:** Trước khi thử dải xung `[min_pulse_us, max_pulse_us]` trên servo thật, hãy tháo tay đòn ra khỏi trục servo (hoặc thử từng servo rời trên bàn) để tránh kẹt cơ khí làm cháy cuộn dây hoặc gãy chi tiết in 3D.
3. **Thử ở tốc độ chậm và bước nhỏ:** Khi đã lắp cơ cấu truyền động, luôn bắt đầu với bước nhảy nhỏ (`1°`–`5°`) và tốc độ thấp (`10`–`25 °/s`), giữ một tay gần công tắc ngắt nguồn vật lý.
4. **Phân biệt STOP phần mềm và ngắt nguồn vật lý (Hardware E-STOP):**
   - Nút **DỪNG KHẨN CẤP (STOP)** trên GUI (gửi gói `STOP`) dừng ngay nội suy trên Arduino và **giữ nguyên xung PWM hiện tại** (`"Motion stopped, PWM held"`) nhằm tránh cánh tay rơi tự do dưới tác dụng trọng lực.
   - Nút **Tắt xung PWM kênh này** (`DISABLE_PWM`) trên tab **Hiệu chuẩn** là lệnh tường minh riêng biệt để ngắt PWM (`setPWM(ch, 0, 4096)`). **Tuyệt đối không cắt PWM đột ngột khi cánh tay đang nâng hoặc mang tải**, vì cơ cấu EEZYbotARM Mk2 không có đối trọng hay phanh cơ khí giữ tải.
   - Khi vận hành phần cứng thật, **bắt buộc** đấu nối công tắc ngắt nguồn khẩn cấp phần cứng (thường đóng NC, ≥ 10 A) nối tiếp trên đường dây `+V` cấp cho PCA9685 (xem chi tiết tại [docs/hardware.md](hardware.md)).
5. **Tạo profile riêng trước khi hiệu chuẩn:** Không ghi đè trực tiếp `EEZYbotARM_Mk2_Default`; hãy tạo hoặc nhân bản profile mới (ví dụ `EEZYbotARM_Mk2_Real`) trong tab **Cấu hình robot** trước khi hiệu chuẩn.

---

## 2. Đo đạc thông số hình học cơ khí

Tham chiếu hướng dẫn đo chi tiết và danh sách tệp STL còn thiếu tại [docs/huong_dan_bo_sung_thong_so_va_file_con_thieu.txt](huong_dan_bo_sung_thong_so_va_file_con_thieu.txt).

### 2.1. Quy ước hệ trục tọa độ gốc (Base Frame)

- **Gốc tọa độ `(0, 0, 0)`:** Tâm trục xoay đế (`base` - J1) tại mặt phẳng chuẩn dưới chân đế.
- **Trục `+Z`:** Hướng thẳng đứng từ dưới lên trên.
- **Trục `+X`:** Hướng thẳng về phía trước của cánh tay khi `base = 0°`.
- **Trục `+Y`:** Vuông góc `+X` và `+Z` theo quy tắc bàn tay phải (`right_handed = true`).
- **Đơn vị thống nhất:** milimét (`mm`) cho chiều dài/tọa độ, độ (`deg`) cho góc khớp.

### 2.2. Các thông số cần đo bằng thước kẹp (tâm-đến-tâm trục quay)

| Trường trong `geometry` | Giá trị tạm (`Default`) | Ý nghĩa & cách đo thực tế |
|---|---|---|
| `base_height_mm` | `95.0` | Khoảng cách thẳng đứng từ mặt đáy chuẩn chân đế lên tâm trục quay khớp Vai (`shoulder`). |
| `base_radial_offset_mm` | `0.0` | Độ lệch ngang theo trục `+X` cục bộ từ tâm trục đế (`base`) đến tâm trục Vai (`shoulder`). Dương nếu nhô ra trước, âm nếu lùi sau. |
| `link1_length_mm` | `135.0` | Chiều dài tâm-đến-tâm của tay đứng chính (`main_arm`), từ trục Vai tới trục Khuỷu. |
| `link2_length_mm` | `147.0` | Chiều dài tâm-đến-tâm của cẳng tay ngang chính (`forearm`), từ trục Khuỷu tới tâm khớp cổ tay. |
| `rear_lever_length_mm` | `50.0` | Chiều dài tay đòn phụ phía sau trong cơ cấu liên kết song song kiểu ABB IRB460. |
| `parallel_link_length_mm` | `135.0` | Chiều dài thanh nối song song (`link_135`). |
| `wrist_horizontal_offset_mm` | `35.0` | Độ lệch ngang từ tâm khớp cổ tay tới mặt gắn đầu kẹp. |
| `wrist_vertical_offset_mm` | `0.0` | Độ lệch thẳng đứng tại khớp cổ tay. |
| `tcp_offset_mm` | `[45.0, 0.0, -15.0]` | Vector độ lệch `[X, Y, Z]` từ mặt gắn cổ tay tới điểm làm việc thực tế của đầu kẹp (TCP). Nếu thay đầu kẹp khác, cập nhật lại thông số này. |

---

## 3. Hiệu chuẩn xung PWM và điểm trung tính (Neutral) cho Servo

### 3.1. Giới hạn an toàn cứng của giao thức và firmware

- Giao thức (`src/hardware/protocol.py`), `CalibrationService` (`src/control/calibration_service.py`) và firmware (`firmware/arduino_controller/arduino_controller.ino`) đều áp dụng giới hạn cứng `MIN_SERVO_PULSE_US = 500` µs và `MAX_SERVO_PULSE_US = 2500` µs, kênh PCA9685 hợp lệ `0..15`, tần số PWM `40..400` Hz (mặc định `50` Hz).
- Công thức quy đổi sang giá trị 12-bit (`4096` ticks) của PCA9685 trong `ServoMapper` (`src/domain/servo_mapping.py`):
  - Chu kỳ PWM: `period_us = 1_000_000.0 / pwm_frequency_hz` (ở 50 Hz là `20_000` µs).
  - Giá trị tick: `tick = round((pulse_us / period_us) * 4096)` (giới hạn trong `0..4095`).

### 3.2. Các bước tìm `neutral_pulse_us`, `min_pulse_us`, `max_pulse_us`

1. Kết nối tới cổng COM của Arduino ở thanh trên cùng, giữ các khớp chưa gắn tải hoặc đã tháo servo horn.
2. Nhấn **Arm Robot** (nút **Gửi xung thử nghiệm** trên tab **Hiệu chuẩn** chỉ mở khóa khi đã kết nối, đã **Arm** và không ở trạng thái **E-STOP**).
3. Chọn khớp cần hiệu chuẩn (`base`, `shoulder`, `elbow`, `gripper`) và xác nhận đúng kênh PCA9685 (`CH0`..`CH3` theo bảng đấu nối).
4. Đặt thanh trượt độ rộng xung về `1500 us` và nhấn **Gửi xung thử nghiệm**. Quan sát trục servo:
   - Nếu muốn vị trí mốc cơ khí tương ứng trùng với một độ rộng xung cụ thể (ví dụ `1500 us` hoặc tinh chỉnh lệch vài chục µs để cánh tay thẳng vạch chuẩn), ghi nhận giá trị đó làm **`neutral_pulse_us`**.
5. Tăng/giảm xung chậm từng bước nhỏ (`±20..50 µs`):
   - Giảm dần từ `1500 us` xuống vùng dự kiến (`600..800 us`) tới khi chạm sát ngưỡng cơ khí an toàn (hoặc vừa đạt góc biên mong muốn mà servo không rung/gầm vì kịch cơ), cộng thêm khoảng dự phòng nhỏ để đặt **`min_pulse_us`**.
   - Tăng dần từ `1500 us` lên vùng dự kiến (`2200..2400 us`) tương tự để đặt **`max_pulse_us`**.
6. Đảm bảo quy tắc ràng buộc của `ConfigValidator`: `min_pulse_us < neutral_pulse_us < max_pulse_us` (hoặc `min_pulse_us <= neutral_pulse_us <= max_pulse_us`).

---

## 4. Thiết lập `zero_offset_deg`, chiều quay (`direction`) và ánh xạ góc

Trong `ServoMapper` (`src/domain/servo_mapping.py`), quan hệ giữa góc khớp động học `joint_angle_deg` và góc servo `servo_angle_deg` được tính như sau:

```text
effective_dir = joint.direction * servo.direction
servo_angle   = servo.zero_offset_deg + effective_dir * (joint_angle - joint.zero_offset_deg)
ratio         = (servo_angle - servo.min_angle_deg) / (servo.max_angle_deg - servo.min_angle_deg)
pulse_us      = round(servo.min_pulse_us + ratio * (servo.max_pulse_us - servo.min_pulse_us))
```

### Cách căn chỉnh thực tế

1. **Xác định `direction` (`+1` hoặc `-1`):**
   - Tăng thử góc khớp ở tab **Điều khiển khớp** với bước nhỏ `5°`.
   - Với `base`: chiều dương phải quay **ngược chiều kim đồng hồ** khi nhìn từ trên (`+Z`) xuống; `base = 0°` hướng thẳng về `+X`. Nếu quay ngược lại, đổi `direction` sang `-1`.
   - Với `shoulder` / `elbow` / `gripper`: kiểm tra hướng nâng cánh tay, vươn cẳng tay hoặc mở kẹp có khớp với chiều mô phỏng 3D hay không; nếu ngược chiều, đổi `direction = -1`.
2. **Xác định `zero_offset_deg`:**
   - Lắp lại servo horn ở góc gần vị trí chuẩn nhất, sau đó tinh chỉnh `zero_offset_deg` (hoặc `neutral_pulse_us`) để góc thực tế đo bằng thước đo góc/eke khớp với góc hiển thị trên phần mềm.
   - Lưu ý trong profile mặc định: khớp `base` có góc động học `[-90°, +90°]` còn `servos.base` dùng dải `[0°, 180°]` với `servos.base.zero_offset_deg = 90.0`, nên `base = 0°` tương ứng góc servo `90°` (`1500 us`).

---

## 5. Giới hạn góc khớp và ràng buộc liên kết song song ABB IRB460

### 5.1. Giới hạn đơn khớp (`joints.<name>`)

Kiểm tra bằng tay ở chế độ **Điều khiển khớp** với tốc độ chậm để xác định góc an toàn không va chạm khung in 3D hay căng dây servo:

- `min_angle_deg` / `max_angle_deg`: biên góc an toàn (`min_angle_deg < max_angle_deg`).
- `home_angle_deg`: tư thế nghỉ an toàn nằm trong `[min_angle_deg, max_angle_deg]`.
- `max_speed_deg_s` / `max_accel_deg_s2`: tốc độ và gia tốc tối đa cho nội suy quỹ đạo.
- `gripper`: cấu hình riêng độc lập tại nhóm `gripper` (`open_angle_deg`, `close_angle_deg`, `min_angle_deg`, `max_angle_deg`, `speed_deg_s`), không tham gia bài toán IK tọa độ XYZ.

### 5.2. Ràng buộc tương đối cơ cấu song song (`relative_constraints`)

Do cơ cấu thanh truyền song song kiểu ABB IRB460 ghép giữa khớp Vai (`shoulder`) và Khuỷu (`elbow`), góc giữa hai khâu không được khép quá sát hoặc duỗi quá thẳng gây kẹt/gãy thanh `link_135`:

- Điều kiện được `JointConstraints.check_relative_constraints` kiểm tra mọi lúc:
  ```text
  elbow_minus_shoulder_min_deg <= (elbow - shoulder) <= elbow_minus_shoulder_max_deg
  ```
- Giá trị tham chiếu ban đầu trong `EEZYbotARM_Mk2_Default.json`: `[-45.0°, +75.0°]`.
- Khi thử nghiệm thực tế, điều chỉnh đồng thời ở mục **2. Giới hạn khớp & Ràng buộc tương đối** trong tab **Cấu hình robot** sao cho tại mọi cặp `(shoulder, elbow)` trong vùng cho phép, tay đòn sau và thanh song song không chạm khung đế hoặc cổ tay.

---

## 6. Lưu thông số và đánh dấu `"calibrated"` để mở khóa Cartesian phần cứng thật

1. Sau khi chỉnh sửa thông số trên tab **Hiệu chuẩn**, nhấn **Lưu thông số hiệu chuẩn vào Profile**:
   - `CalibrationService` tự động chuyển `calibration_status` sang `"in_progress"`, kiểm tra hợp lệ qua `ConfigValidator`, đồng bộ `CONFIG_SERVO` xuống phần cứng (nếu đang kết nối) và áp dụng profile vào mô hình FK/IK/Workspace.
2. Kiểm tra đối chiếu thực tế ở 3–5 tư thế khác nhau: đo tọa độ `(X, Y, Z)` của đầu TCP bằng thước so với giá trị `TCP ước tính` trên mô phỏng 3D và tab **Tổng quan**.
3. Khi tất cả các bước đã đạt yêu cầu an toàn, tích chọn đầy đủ **4 mục kiểm tra bắt buộc** (`REQUIRED_CALIBRATION_CHECKS`) trong tab **Hiệu chuẩn**:
   - `geometry_verified`: Đã đo và xác nhận kích thước hình học thực tế.
   - `joint_limits_verified`: Đã kiểm tra giới hạn góc khớp an toàn không va chạm.
   - `servo_pulses_verified`: Đã thử xung PWM Min / Neutral / Max từng servo.
   - `home_pose_verified`: Đã xác nhận tư thế Home an toàn.
4. Nhấn **Xác nhận hoàn tất hiệu chuẩn (Đánh dấu calibrated)**:
   - `CalibrationService.mark_calibrated()` chuyển `calibration_status = "calibrated"`.
   - `RobotModel.cartesian_hardware_allowed` trả về `True`, từ đó mở khóa nút **Di chuyển (MOVE)** và **Cartesian Jog** khi đang kết nối **Phần cứng thật (Serial COM)**.
   - Mọi chỉnh sửa thông số hình học, khớp hoặc servo sau này qua `CalibrationService` sẽ tự động đưa `calibration_status` về `"in_progress"` để yêu cầu xác nhận lại trước khi chạy Cartesian thật.
