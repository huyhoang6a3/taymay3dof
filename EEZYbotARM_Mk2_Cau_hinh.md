# Cấu hình phần cứng robot EEZYbotARM Mk2

Tổng hợp cấu hình cơ khí và điện tử cho robot đang xây dựng.
Mục đánh dấu **(giả định)** là chưa được xác nhận, cần kiểm tra lại với bản thực tế.

---

## 1. Tổng quan

| Thông tin | Giá trị |
|---|---|
| Mẫu robot | EEZYbotARM Mk2 (tác giả: daGHIZmo) |
| Loại | Cánh tay robot in 3D, 4 bậc tự do |
| Các trục | Xoay đế, vai, khuỷu, kẹp |
| Động học | Cơ cấu liên kết ABB IRB460, thu nhỏ tỉ lệ 1:7 |
| Giấy phép | CC-BY-NC (phi thương mại, ghi công tác giả) |
| Nguồn thiết kế | Thingiverse (thing 1454048), Onshape, MyMiniFactory |
| Hướng dẫn lắp | https://www.instructables.com/EEZYbotARM-Mk2-3D-Printed-Robot/ |

Đặc điểm thiết kế:
- Đầu kẹp tháo thay nhanh (khớp nối nhanh).
- Dây đi âm bên trong các tay đòn lớn.
- Trục xoay đứng đỡ bằng bi cầu.
- Chưa có đối trọng hoặc lò xo cân bằng cho tay chính (tác giả đang cân nhắc).

---

## 2. Cơ khí

### 2.1 Chi tiết in 3D

- Số chi tiết: khoảng 20.
- Một số tên file: `EBAmk2_001_base`, `002_mainarm`, `003_varm`, `004_link135`, `017_claw finger sx`, `018_claw gear driven`, `019_drive cover`. Danh sách đầy đủ có trong bộ STL trên Thingiverse.
- Bàn in cần khoảng 200 x 200 mm.
- Một số chi tiết cần support, điển hình là tay ngang chính (006). Các file STL đã được xoay sẵn để hạn chế support.
- Thông số tác giả dùng: Prusa i3, độ phân giải 0.3 mm, infill 30%, vật liệu ABS. PLA cũng dùng được.
- Độ khó in cao hơn Mk1 do kích thước và hình dạng chi tiết.

### 2.2 Phần cứng không in

| Hạng mục | Số lượng |
|---|---|
| Servo 995 hoặc 946 | 3 (một nguồn ghi 3 hoặc 4) |
| Servo SG90 | 1 |
| Vít M6x25 | 1 |
| Đai ốc tự khóa M6 | 1 |
| Vít M4x20 | 5 |
| Vít M4x30 | 1 |
| Vít M4x40 | 1 |
| Thanh ren M4 dài 60 mm | 1 |
| Thanh ren M4 dài 32 mm | 1 |
| Đai ốc tự khóa M4 | 9 |
| Vít M3x20 | 2 |
| Vít M3x10 đầu lục giác chìm | 1 |
| Đai ốc tự khóa M3 | 2 |
| Bi cầu Ø6 mm | 25 |
| Vòng bi 606zz | 1 |
| Vòng đệm M4 | một ít |

Ghi chú: một số tài liệu nhắc đến ống đồng dài 24 mm để nối đế với tay chính. Chi tiết này lấy từ bản Mk1, cần kiểm tra lại với Mk2.

### 2.3 Lưu ý lắp ráp

- Mọi khớp quay trên vít M4 (hoặc #8-32 nếu dùng hệ inch).
- Lỗ khớp thiết kế khá chặt, có thể doa lại bằng mũi khoan đúng cỡ.
- Đai ốc tự khóa: siết đến khi khớp bị khóa, sau đó nới dần đến khi quay trơn và còn rất ít độ rơ.
- Hai trục của tay đứng chính dùng thanh ren M4.
- Gom dây về phía sau robot, chừa độ chùng để trục xoay đứng không kéo dây.

---

## 3. Điện tử

| Thành phần | Chi tiết |
|---|---|
| Vi điều khiển | Arduino Uno R3 |
| Mạch điều khiển servo | PCA9685 16 kênh PWM, giao tiếp I2C, địa chỉ 0x40 |
| Nguồn servo | Nguồn ngoài 5-6V, tối thiểu 3A **(giả định)** |
| Tụ lọc | 470-1000 µF giữa V+ và GND trên PCA9685 (khuyến nghị) |

### 3.1 Sơ đồ nối dây

| PCA9685 | Nối tới |
|---|---|
| VCC | 5V của Uno (chỉ cấp cho mạch logic) |
| GND | GND của Uno |
| SDA | A4 |
| SCL | A5 |
| V+ | Nguồn ngoài 5-6V |
| GND nguồn ngoài | Chung mass với GND của Uno |

### 3.2 Gán kênh servo

| Kênh | Khớp | Servo |
|---|---|---|
| 0 | Xoay đế | 995/946 **(giả định)** |
| 1 | Vai | 995/946 **(giả định)** |
| 2 | Khuỷu | 995/946 **(giả định)** |
| 3 | Kẹp | SG90 |

Lưu ý quan trọng:
- Không cấp nguồn servo từ chân 5V của Uno.
- Dây tín hiệu servo (cam hoặc vàng) quay về phía chân PWM.
- Nếu Uno bị reset hoặc servo giật khi chuyển động, nguyên nhân thường là nguồn không đủ dòng.

---

## 4. Việc cần làm

- [ ] In đủ các chi tiết và kiểm tra dung sai lỗ khớp.
- [ ] Mua đủ phần cứng theo bảng 2.2.
- [ ] Lắp cơ khí, tinh chỉnh độ chặt các khớp.
- [ ] Nối điện theo mục 3, kiểm tra từng servo riêng lẻ trước khi chạy cả cánh tay.
- [ ] (Tùy chọn) Thêm đối trọng hoặc lò xo cân bằng cho tay chính.

---

## 5. Nguồn tham khảo

- Instructables: https://www.instructables.com/EEZYbotARM-Mk2-3D-Printed-Robot/
- Thingiverse: https://www.thingiverse.com/thing:1454048
- MyMiniFactory: https://www.myminifactory.com/object/3d-print-46620
