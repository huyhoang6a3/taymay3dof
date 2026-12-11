# Tài liệu Phần cứng & Đấu nối Điện tử (EEZYbotARM Mk2)

Tài liệu này mô tả sơ đồ đấu nối phần cứng chuẩn giữa **Arduino Uno R3**, mạch **PCA9685 (I2C 16 kênh PWM)**, bộ nguồn servo ngoài và các biện pháp an toàn khi thử nghiệm robot thật.

---

## 1. Sơ đồ đấu nối tổng thể

```text
+-------------------+         I2C & Logic          +-----------------------+
|   Arduino Uno R3  |                              |    PCA9685 (0x40)     |
|                   |                              |                       |
|   5V  ------------+----------------------------->| VCC (Logic only)      |
|   GND ------------+--------------+-------------->| GND (Logic & Common)  |
|   A4 (SDA) -------+--------------+-------------->| SDA                   |
|   A5 (SCL) -------+--------------+-------------->| SCL                   |
|                   |              |               |                       |
|   USB <---> PC    |              |               | V+  <---+---[C 470-1000uF]---+
+-------------------+              |               |         |                    |
                                   |               | CH0..3  |   +---[E-STOP NC]--+
                                   |               +----|----+   |                |
                                   |                    |        |                |
                              Common GND           Servos (4x)   |                |
                                   |                             |                |
                                   +-----------------------------+---(-) PSU (+)--+
                                                                  External 5-6V >=3A
```

---

## 2. Bảng kết nối chân chi tiết

| Thiết bị nguồn | Chân nguồn | Kết nối tới | Chân đích | Ghi chú quan trọng |
|---|---|---|---|---|
| Arduino Uno R3 | `5V` | PCA9685 | `VCC` | **Chỉ cấp nguồn logic** cho chip PCA9685, tuyệt đối không dùng cấp cho servo. |
| Arduino Uno R3 | `GND` | PCA9685 + Nguồn ngoài | `GND` | **Bắt buộc nối chung mass (Common GND)** giữa Uno, PCA9685 và nguồn ngoài. |
| Arduino Uno R3 | `A4` | PCA9685 | `SDA` | Đường dữ liệu I2C. |
| Arduino Uno R3 | `A5` | PCA9685 | `SCL` | Đường xung nhịp I2C. |
| Nguồn ngoài (5-6V, ≥ 3A) | `+V` | Công tắc E-STOP → PCA9685 | `V+` | Cấp dòng tải chính cho các servo. |
| Tụ hóa 470–1000 µF (≥ 10V) | `+` / `-` | PCA9685 | `V+` / `GND` | Đấu đúng cực tính ngay sát cầu đấu `V+`/`GND` trên PCA9685 để chống sụt áp. |

> **Cảnh báo điện áp & dòng điện:**
> - **KHÔNG BAO GIỜ** cấp nguồn động lực servo từ chân `5V` của Arduino Uno R3. Dòng khởi động và giữ tải của các servo MG995/MG946 dễ vượt 2–3 A, gây sụt áp, reset Arduino hoặc hỏng mạch ổn áp trên Uno.
> - Đảm bảo dây nguồn `V+` và `GND` đủ tiết diện và chắc chắn; nối ngược cực tụ lọc hoặc nguồn ngoài có thể làm hỏng PCA9685 và servo ngay lập tức.

---

## 3. Gán kênh servo tham chiếu trên PCA9685

Tham chiếu theo [EEZYbotARM_Mk2_Cau_hinh.md](../EEZYbotARM_Mk2_Cau_hinh.md):

| Kênh PCA9685 | Khớp (`joint`) | Loại servo dự kiến | Ghi chú |
|---|---|---|---|
| `CH0` | `base` (Xoay đế) | MG995 / MG946 (giả định) | Kiểm tra chiều quay và góc giới hạn trong profile |
| `CH1` | `shoulder` (Vai) | MG995 / MG946 (giả định) | Khớp chịu tải trọng lực lớn nhất |
| `CH2` | `elbow` (Khuỷu) | MG995 / MG946 (giả định) | Kiểm tra ràng buộc góc tương đối với Shoulder |
| `CH3` | `gripper` (Kẹp) | SG90 | Giới hạn biên xung tránh kẹt bánh răng kẹp |

> Khi lắp dây servo vào PCA9685, dây tín hiệu (màu cam hoặc vàng) quay về phía hàng chân `PWM` (thường là hàng trên), dây đỏ vào `V+`, dây nâu/đen vào `GND`.

---

## 4. Khuyến nghị công tắc ngắt khẩn cấp phần cứng (Hardware E-Stop)

- **Phân biệt E-STOP phần mềm (`STOP`) và E-STOP phần cứng:**
  - Lệnh `STOP` trên phần mềm và firmware thực hiện **dừng nội suy ngay lập tức và giữ nguyên xung PWM hiện tại** để tránh cánh tay rơi tự do dưới tác dụng trọng lực (đặc biệt khi đang mang tải).
  - Tuy nhiên, `STOP` phần mềm **không thể thay thế** ngắt nguồn vật lý trong trường hợp khẩn cấp về điện/cơ khí (cháy cuộn dây servo, kẹt cơ khí gây quá dòng, mất kết nối điều khiển).
- **Khuyến nghị đấu nối:**
  - Lắp một **nút nhấn dừng khẩn cấp thường đóng (NC Emergency Stop Switch)** có dòng định mức ≥ 10 A nối tiếp trên đường dây dương `+V` từ bộ nguồn ngoài tới chân `V+` của PCA9685 (giữ nguyên nguồn USB/logic cho Arduino nếu muốn quan sát log, hoặc ngắt tổng nguồn ngoài ngay lập tức khi có sự cố).
  - Đặt nút E-STOP ở vị trí thuận tay người vận hành, tách biệt khỏi vùng quét của cánh tay robot.

---

## 5. Checklist kiểm tra an toàn trước khi vận hành (Safe Testing Checklist)

1. **Kiểm tra đấu nối khi chưa cấp điện:**
   - Xác nhận đúng cực tính `V+` / `GND` nguồn ngoài và tụ lọc 470–1000 µF.
   - Xác nhận đã nối **Common GND** giữa nguồn ngoài, PCA9685 và Arduino Uno.
   - Xác nhận chân `5V` của Uno chỉ nối tới `VCC` (logic) của PCA9685, **không** nối sang `V+`.
   - Kiểm tra địa chỉ I2C PCA9685 (`0x40` mặc định).
2. **Tháo tay đòn (servo horn) trước lần thử đầu:**
   - Trước khi chạy các góc chưa hiệu chuẩn, tháo horn khỏi trục servo hoặc thử từng servo rời trên bàn để xác định dải xung an toàn `[min_pulse_us, max_pulse_us]`.
3. **Kiểm tra khởi động không tự chạy:**
   - Cấp USB và bật nguồn servo; xác nhận robot **không tự quay về Home** khi khởi động Arduino hay khi vừa kết nối phần mềm.
4. **Kiểm tra giới hạn xung và Arming:**
   - Xác nhận phần mềm không gửi được lệnh nếu chưa **Arm** hoặc đang ở trạng thái **E-STOP**.
   - Dùng `SET_SERVO_PULSE` với biên xung bảo thủ (ví dụ quanh 1500 µs, thay đổi từng bước nhỏ ±20..50 µs).
5. **Kiểm tra STOP, Watchdog và mất kết nối USB:**
   - Phát lệnh chuyển động tốc độ chậm (`speed` thấp), nhấn `STOP` và xác nhận cánh tay dừng ngay tại chỗ và giữ vị trí (không tụt rơi).
   - Thử ngắt kết nối USB giữa chừng để xác nhận Arduino kích hoạt **Watchdog timeout** (dừng sau 5 giây, giữ PWM) và phần mềm Python xóa hàng đợi lệnh, chuyển về trạng thái `DISCONNECTED`, **không tự chạy lại lệnh cũ** khi kết nối lại.
6. **Theo dõi nhiệt độ và dòng điện:**
   - Trong 5 phút đầu vận hành có tải nhẹ, kiểm tra servo, PCA9685 và nguồn ngoài không bị nóng bất thường hoặc gây reset Arduino.
