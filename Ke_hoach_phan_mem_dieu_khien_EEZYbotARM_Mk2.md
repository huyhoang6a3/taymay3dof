# KẾ HOẠCH XÂY DỰNG PHẦN MỀM ĐIỀU KHIỂN ROBOT EEZYbotARM Mk2

**Phiên bản:** 1.1\
**Trạng thái:** Đề xuất thiết kế và triển khai\
**Nền tảng dự kiến:** Python Desktop Application + Arduino Uno R3 +
PCA9685

------------------------------------------------------------------------

## 1. Mục tiêu và phạm vi dự án

Xây dựng phần mềm máy tính có giao diện đồ họa để điều khiển cánh tay
robot **EEZYbotARM Mk2**, hỗ trợ hai chế độ điều khiển:

1.  **Cartesian Control:** Điều khiển theo tọa độ đầu công tác (End
    Effector) trong không gian Descartes.
2.  **Joint Control:** Điều khiển trực tiếp theo góc của từng
    khớp/servo.

Hai chế độ sử dụng chung tầng quản lý chuyển động, giao tiếp phần cứng
và các cơ chế kiểm tra an toàn.

Một yêu cầu thiết kế quan trọng là phần mềm phải cho phép người dùng
**tùy chỉnh các thông số kỹ thuật và hình học của tay máy**. Kích thước,
vị trí trục, giới hạn khớp, cách lắp servo và cơ cấu truyền động thực tế
có thể sai khác so với bản thiết kế gốc hoặc thay đổi sau khi sửa chữa,
thay thế, nâng cấp cơ khí. Vì vậy, không được cố định các thông số hình
học và hiệu chuẩn trực tiếp trong mã nguồn.

### 1.1. Mục tiêu cụ thể

-   Kết nối máy tính với Arduino qua USB Serial.
-   Điều khiển độc lập từng servo và điều khiển đồng thời nhiều khớp.
-   Nhập tọa độ X, Y, Z để điều khiển End Effector thông qua động học
    nghịch (IK).
-   Tính toán động học thuận (FK) để xác định vị trí đầu công tác từ các
    góc khớp.
-   Hiệu chỉnh thông số hình học, giới hạn khớp, chiều quay và ánh xạ
    góc-servo.
-   Lưu nhiều cấu hình robot, cho phép chỉnh sửa và khôi phục cấu hình.
-   Mô phỏng trạng thái và chuyển động robot trên giao diện 3D.
-   Kiểm tra vùng làm việc, giới hạn khớp và điều kiện chuyển động trước
    khi gửi lệnh.
-   Có chức năng dừng chuyển động và xử lý lỗi kết nối.

### 1.2. Phạm vi phiên bản đầu

-   Điều khiển vị trí XYZ của End Effector; chưa bắt buộc điều khiển
    hướng (orientation) của đầu công tác.
-   Điều khiển bốn kênh servo: Base, Shoulder, Elbow và Gripper theo cấu
    hình dự kiến.
-   Chưa yêu cầu phản hồi vị trí thực từ encoder. Nếu không có cảm biến,
    phần mềm phải ghi rõ vị trí hiển thị là **giá trị ước tính theo
    lệnh**, không phải vị trí đo thực tế.
-   Chưa triển khai tự động nhận dạng vật thể, gắp vật bằng thị giác máy
    tính hoặc lập kế hoạch nhiệm vụ tự động.

------------------------------------------------------------------------

## 2. Cấu hình phần cứng tham chiếu

Thông tin dưới đây được lấy từ tài liệu cấu hình phần cứng hiện có. Các
mục được đánh dấu giả định phải được xác nhận trên robot thực tế trước
khi vận hành.

  -----------------------------------------------------------------------
  Thành phần                          Cấu hình tham chiếu
  ----------------------------------- -----------------------------------
  Mẫu robot                           EEZYbotARM Mk2

  Loại                                Cánh tay robot in 3D

  Số bậc tự do dự kiến                4

  Các khớp                            Xoay đế, vai, khuỷu, kẹp

  Vi điều khiển                       Arduino Uno R3

  Mạch điều khiển servo               PCA9685 16 kênh PWM

  Giao tiếp Uno - PCA9685             I2C

  Địa chỉ PCA9685                     0x40 (cần xác nhận)

  Giao tiếp máy tính - Arduino        USB Serial

  Nguồn servo                         Nguồn ngoài 5--6 V; dòng tối thiểu
                                      3 A là giả định cần kiểm tra

  Tụ lọc nguồn                        Khuyến nghị 470--1000 µF trên đường
                                      nguồn servo
  -----------------------------------------------------------------------

### 2.1. Ánh xạ kênh servo tham chiếu

  Kênh PCA9685   Khớp             Loại servo dự kiến
  -------------- ---------------- ------------------------
  CH0            Base - xoay đế   MG995/MG946 (giả định)
  CH1            Shoulder - vai   MG995/MG946 (giả định)
  CH2            Elbow - khuỷu    MG995/MG946 (giả định)
  CH3            Gripper - kẹp    SG90

Ánh xạ trên phải có thể chỉnh sửa trong phần mềm hoặc tệp cấu hình.
Không mặc định rằng mọi robot sau khi sửa đổi vẫn sử dụng đúng ánh xạ
này.

### 2.2. Nguyên tắc về nguồn và an toàn điện

-   Không cấp nguồn servo công suất lớn từ chân 5 V của Arduino Uno.
-   Servo dùng nguồn ngoài phù hợp; GND nguồn servo, PCA9685 và Arduino
    phải nối chung.
-   Kiểm tra dòng tải, dây dẫn, đầu nối và nhiệt độ linh kiện khi vận
    hành.
-   Khi robot có tải, phải đánh giá nguy cơ cánh tay tụt/rơi nếu ngắt
    mô-men hoặc mất nguồn.

------------------------------------------------------------------------

## 3. Kiến trúc tổng thể

### 3.1. Sơ đồ luồng điều khiển

``` text
                  DESKTOP APPLICATION
                           |
             +-------------+-------------+
             |                           |
       MODE 1: CARTESIAN            MODE 2: JOINT
       Input X, Y, Z                Input joint angles
             |                           |
       Workspace check              Joint-limit check
             |                           |
       Inverse Kinematics                 |
             |                           |
       Target joint angles                |
             +-------------+-------------+
                           |
                    Motion Controller
              (interpolation, speed, validation)
                           |
                   Hardware Interface
                           |
                     USB Serial
                           |
                      Arduino Uno
                           |
                        PCA9685
                           |
                  Four servo channels
                           |
                       Robot arm
```

### 3.2. Phân chia trách nhiệm

**Ứng dụng Python trên máy tính:**

-   Giao diện người dùng.
-   Quản lý cấu hình robot.
-   FK, IK và tính toán vùng làm việc.
-   Kiểm tra giới hạn và tính hợp lệ của mục tiêu.
-   Nội suy/lập kế hoạch chuyển động ở mức ứng dụng.
-   Mô phỏng 3D và hiển thị trạng thái.
-   Giao tiếp Serial, ghi log và quản lý preset.

**Arduino Uno:**

-   Nhận và phân tích lệnh.
-   Kiểm tra định dạng, phạm vi lệnh và trạng thái cho phép.
-   Điều khiển PCA9685 và servo.
-   Thực hiện chuyển động theo lệnh đã nhận.
-   Phản hồi kết quả thực thi/lỗi.
-   Xử lý lệnh STOP theo thiết kế firmware.

Không để Arduino phụ thuộc vào thuật toán GUI hoặc thư viện mô phỏng của
máy tính.

------------------------------------------------------------------------

## 4. Chế độ 1 - Cartesian Control

### 4.1. Mục đích

Cho phép người dùng điều khiển vị trí đầu công tác bằng tọa độ X, Y, Z.
Phần mềm chuyển đổi tọa độ mục tiêu thành góc khớp thông qua thuật toán
IK.

### 4.2. Chức năng

**A. Nhập tọa độ trực tiếp**

Người dùng nhập:

-   X (mm)
-   Y (mm)
-   Z (mm)

Sau đó nhấn `MOVE` để yêu cầu robot di chuyển đến vị trí mục tiêu.

**B. Điều khiển dịch chuyển tương đối (Jogging)**

-   X+, X-
-   Y+, Y-
-   Z+, Z-

Cho phép chọn bước dịch chuyển, ví dụ 1 mm, 5 mm, 10 mm hoặc 20 mm. Các
giá trị bước phải có thể cấu hình.

**C. Hiển thị trạng thái tọa độ**

-   Tọa độ mục tiêu.
-   Tọa độ ước tính hiện tại từ FK.
-   Sai khác giữa tọa độ mục tiêu và tọa độ ước tính.
-   Trạng thái hợp lệ/không hợp lệ của điểm đích.

### 4.3. Quy trình xử lý lệnh Cartesian

1.  Nhận tọa độ X, Y, Z.
2.  Kiểm tra dữ liệu đầu vào và đơn vị.
3.  Kiểm tra tọa độ có nằm trong vùng làm việc tính toán hay không.
4.  Chạy IK dựa trên cấu hình hình học đang được chọn.
5.  Nếu có nhiều nghiệm, chọn nghiệm phù hợp với giới hạn khớp và trạng
    thái hiện tại.
6.  Kiểm tra giới hạn góc, va chạm đã mô hình hóa và các điều kiện an
    toàn.
7.  Tính toán quỹ đạo/nội suy chuyển động.
8.  Gửi lệnh đến Arduino.
9.  Nhận phản hồi và cập nhật trạng thái giao diện.
10. Nếu không tìm được nghiệm hoặc lệnh bị từ chối, thông báo rõ nguyên
    nhân và không gửi chuyển động không hợp lệ.

### 4.4. Động học

Cần xây dựng:

-   **Forward Kinematics (FK):** Góc khớp → tọa độ End Effector.
-   **Inverse Kinematics (IK):** Tọa độ End Effector → góc khớp.
-   **Workspace:** Miền tọa độ có thể đạt được.
-   **Joint Limit Checking:** Kiểm tra giới hạn từng khớp.

Không được mặc định áp dụng mô hình hai khâu đơn giản cho toàn bộ
EEZYbotARM Mk2. Cần khảo sát cơ cấu liên kết thực tế, xác định trục
quay, chiều dài thanh, điểm nối và quan hệ truyền động. Mô hình FK/IK
phải phản ánh đúng cơ cấu thực tế hoặc phải nêu rõ các giả thiết gần
đúng.

Phiên bản đầu chỉ cần điều khiển XYZ. Góc định hướng của đầu công tác có
thể được xem xét ở phiên bản sau.

------------------------------------------------------------------------

## 5. Chế độ 2 - Joint Control

### 5.1. Mục đích

Cho phép người dùng điều khiển trực tiếp từng khớp bằng góc đặt.

### 5.2. Giao diện và chức năng

Mỗi khớp có:

-   Thanh trượt (slider).
-   Ô nhập góc bằng bàn phím.
-   Nút tăng/giảm góc theo bước.
-   Hiển thị góc đặt.
-   Hiển thị giá trị lệnh đã gửi/giá trị ước tính.
-   Giới hạn góc nhỏ nhất và lớn nhất.

Các khớp tham chiếu:

  Khớp   Tên hiển thị   Chức năng
  ------ -------------- ------------------
  J1     Base           Xoay đế
  J2     Shoulder       Nâng/hạ tay
  J3     Elbow          Điều khiển khuỷu
  J4     Gripper        Đóng/mở kẹp

### 5.3. Preset tư thế

Cho phép tạo, sửa, xóa, đặt tên và gọi lại các tư thế. Ví dụ minh họa:

  Preset     Base   Shoulder   Elbow   Gripper
  -------- ------ ---------- ------- ---------
  Home        90°        90°     90°       30°
  Pick        90°        60°    120°       60°
  Place      120°       100°     80°       20°

Các giá trị này chỉ là ví dụ giao diện, không phải góc an toàn đã xác
nhận. Preset phải được kiểm tra lại theo giới hạn và cấu hình robot đang
hoạt động trước khi thực thi.

------------------------------------------------------------------------

## 6. Tùy chỉnh thông số kỹ thuật và cấu hình cơ khí

Đây là yêu cầu cốt lõi của phần mềm. Robot thực tế có thể có sai số lắp
ráp, thay đổi kích thước chi tiết, thay servo, thay horn, thay điểm gá
hoặc chỉnh sửa liên kết. Do đó, phần mềm phải có **Robot Configuration /
Robot Calibration** riêng, không yêu cầu sửa mã nguồn khi thay đổi thông
số.

### 6.1. Nguyên tắc thiết kế

-   Tách toàn bộ thông số robot khỏi mã nguồn.
-   Cho phép chỉnh sửa trong màn hình Settings.
-   Lưu cấu hình dưới dạng JSON có phiên bản.
-   Có cấu hình mặc định tham chiếu nhưng không coi đó là thông số đã
    đo.
-   Cho phép tạo nhiều profile cho các phiên bản cơ khí khác nhau.
-   Khi thay đổi thông số hình học, phải tính toán lại FK, IK và
    workspace.
-   Ghi nhận thời điểm, nội dung thay đổi và profile đang sử dụng.
-   Có chức năng sao lưu, nhập, xuất và khôi phục cấu hình.
-   Không tự động áp dụng cấu hình chưa được xác nhận khi robot đang
    chuyển động.

### 6.2. Nhóm A - Thông số hình học tay máy

Cho phép tùy chỉnh các thông số hình học cần thiết cho mô hình động học,
tùy theo cơ cấu thực tế:

  -----------------------------------------------------------------------
  Thông số                Ý nghĩa                 Đơn vị
  ----------------------- ----------------------- -----------------------
  Base height             Chiều cao từ mặt chuẩn  mm
                          đến trục vai hoặc mốc   
                          hình học đã định nghĩa  

  Base offset             Độ lệch của trục đế so  mm
                          với hệ tọa độ gốc       

  Link 1 length           Kích thước liên kết thứ mm
                          nhất theo định nghĩa mô 
                          hình                    

  Link 2 length           Kích thước liên kết thứ mm
                          hai theo định nghĩa mô  
                          hình                    

  Link 3 / tool offset    Độ lệch từ khớp cuối    mm
                          đến điểm TCP            

  Joint axis offsets      Độ lệch vị trí các trục mm
                          khớp                    

  Joint zero offsets      Độ lệch mốc zero hình   degree
                          học                     

  Tool Center Point (TCP) Vị trí điểm công tác so mm
                          với mặt bích/đầu kẹp    
  -----------------------------------------------------------------------

Tên và số lượng tham số cuối cùng phải được xác định theo mô hình cơ khí
thực tế. Không được dùng các trường không phù hợp với cơ cấu chỉ để làm
đầy biểu mẫu.

Cần hỗ trợ nhập tọa độ/độ lệch theo hệ trục đã quy ước và mô tả rõ điểm
đo của từng kích thước để tránh hiểu nhầm.

### 6.3. Nhóm B - Thông số từng khớp

Mỗi khớp cần có cấu hình riêng:

  Thông số           Ý nghĩa
  ------------------ -------------------------------------------
  Joint name         Tên khớp
  Joint type         Loại khớp, ví dụ revolute
  Min angle          Giới hạn góc nhỏ nhất
  Max angle          Giới hạn góc lớn nhất
  Zero offset        Độ lệch góc zero
  Direction          Chiều quay thuận/nghịch
  Home angle         Góc tư thế Home
  Max speed          Tốc độ góc tối đa cho phép ở mức ứng dụng
  Max acceleration   Gia tốc góc tối đa nếu được hỗ trợ
  Enabled            Bật/tắt khớp trong cấu hình

Các giới hạn phải được xác nhận bằng thử nghiệm cơ khí an toàn. Không
mặc định mọi servo đều có hành trình sử dụng an toàn 0--180°.

### 6.4. Nhóm C - Hiệu chuẩn servo và PCA9685

Cho phép tùy chỉnh:

-   Kênh PCA9685 của từng servo.
-   Tần số PWM.
-   Xung PWM nhỏ nhất/lớn nhất (microsecond hoặc đơn vị phù hợp với
    firmware).
-   Góc tương ứng với xung nhỏ nhất/lớn nhất.
-   Góc trung tâm.
-   Chiều quay.
-   Offset hiệu chuẩn.
-   Tỉ lệ chuyển đổi góc sang xung nếu cần.
-   Loại servo và ghi chú phần cứng.

Phần mềm phải kiểm tra cấu hình không trùng kênh ngoài ý muốn, không có
dải PWM đảo/ngược bất hợp lý và không tạo lệnh vượt ngưỡng đã khai báo.

### 6.5. Nhóm D - Thông số đầu công tác và kẹp

Cho phép cấu hình:

-   Loại đầu công tác.
-   TCP offset theo X, Y, Z.
-   Góc đóng kẹp.
-   Góc mở kẹp.
-   Giới hạn đóng/mở.
-   Độ rộng kẹp ước tính nếu có dữ liệu cơ khí.
-   Offset do thay đổi đầu kẹp.

Khi thay đầu kẹp hoặc công cụ, người dùng có thể tạo profile TCP mới mà
không phải sửa thuật toán động học.

### 6.6. Nhóm E - Thông số chuyển động

Cho phép tùy chỉnh:

-   Tốc độ chuyển động mặc định.
-   Tốc độ tối đa theo từng khớp.
-   Gia tốc/giảm tốc nếu hỗ trợ.
-   Bước Jog theo XYZ.
-   Bước Jog theo góc.
-   Thời gian nội suy hoặc chu kỳ cập nhật.
-   Kiểu nội suy.
-   Tốc độ đóng/mở kẹp.

Các giá trị mặc định phải được thử nghiệm trên robot thật và đặt ở mức
thận trọng.

### 6.7. Nhóm F - Hệ tọa độ

Cần định nghĩa rõ:

-   Hệ tọa độ Base.
-   Gốc tọa độ robot.
-   Chiều dương của X, Y, Z.
-   Đơn vị chiều dài.
-   Quy ước góc và chiều quay.
-   Vị trí TCP.
-   Mối liên hệ giữa hệ tọa độ mô phỏng và robot thật.

Giao diện phải có hình minh họa trục tọa độ và cho phép người dùng xem
quy ước trước khi điều khiển.

### 6.8. Quản lý profile cấu hình

Phần mềm cần hỗ trợ:

-   Tạo profile mới.
-   Đặt tên profile.
-   Nhân bản profile.
-   Chỉnh sửa profile.
-   Chọn profile đang hoạt động.
-   Xuất profile ra JSON.
-   Nhập profile từ JSON.
-   Khôi phục profile mặc định.
-   Hiển thị thông tin phiên bản và ngày cập nhật.

Ví dụ các profile:

-   `EEZYbotARM_Mk2_Default`
-   `EEZYbotARM_Mk2_Calibrated`
-   `EEZYbotARM_Mk2_Modified_Gripper`

Khi thay đổi cơ cấu cơ khí, người dùng tạo profile mới hoặc nhân bản
profile hiện tại, sau đó cập nhật kích thước, offset, giới hạn và hiệu
chuẩn tương ứng.

### 6.9. Kiểm tra tính hợp lệ và áp dụng cấu hình

Trước khi lưu hoặc áp dụng, phần mềm cần:

1.  Kiểm tra trường bắt buộc.
2.  Kiểm tra kiểu dữ liệu và đơn vị.
3.  Kiểm tra giá trị min/max.
4.  Kiểm tra kênh servo và ánh xạ khớp.
5.  Kiểm tra tính nhất quán của thông số hình học.
6.  Kiểm tra khả năng tính FK/IK với cấu hình mới.
7.  Cảnh báo nếu cấu hình làm thay đổi đáng kể workspace.
8.  Yêu cầu xác nhận trước khi áp dụng cấu hình đang hoạt động.
9.  Không áp dụng cấu hình khi robot đang chuyển động.
10. Lưu bản cấu hình trước đó để có thể khôi phục.

Cần phân biệt rõ **thông số thiết kế**, **thông số đo thực tế** và
**thông số hiệu chuẩn**. Không tự động coi việc thay đổi một kích thước
là đã hiệu chuẩn toàn bộ robot.

### 6.10. Quy trình hiệu chuẩn đề xuất

1.  Đưa robot về trạng thái an toàn, tháo tải nếu cần.
2.  Kiểm tra cơ khí và xác định các mốc đo.
3.  Đo kích thước các liên kết, vị trí trục và TCP.
4.  Cấu hình kênh servo, chiều quay và dải xung an toàn.
5.  Thử từng servo ở vùng góc nhỏ, tốc độ thấp.
6.  Xác định góc zero và offset.
7.  Kiểm tra giới hạn cơ khí từng khớp.
8.  Cập nhật profile.
9.  Kiểm thử FK bằng một số tư thế đã đo.
10. Kiểm thử IK với các tọa độ nằm trong vùng làm việc an toàn.
11. So sánh tọa độ dự đoán với vị trí đo thực tế và hiệu chỉnh nếu cần.
12. Lưu profile đã xác nhận.

Nếu cần độ chính xác cao, nên bổ sung quy trình hiệu chuẩn nhiều tư thế
và phương pháp ước lượng tham số từ dữ liệu đo. Không thể bảo đảm độ
chính xác thực tế chỉ bằng việc nhập kích thước danh nghĩa.

------------------------------------------------------------------------

## 7. Giao diện phần mềm

Đề xuất giao diện Desktop Application gồm các màn hình:

  Màn hình              Chức năng
  --------------------- -----------------------------------------------
  Dashboard             Trạng thái robot, kết nối, profile đang dùng
  Cartesian Control     Điều khiển XYZ
  Joint Control         Điều khiển góc từng khớp
  3D Simulation         Hiển thị mô hình và chuyển động
  Robot Configuration   Chỉnh sửa kích thước, trục và thông số cơ khí
  Servo Calibration     Hiệu chuẩn servo, PWM, chiều quay, offset
  Motion Settings       Tốc độ, gia tốc, bước Jog
  Presets               Lưu và gọi tư thế
  Logs                  Lịch sử lệnh, phản hồi và lỗi

### 7.1. Dashboard

Hiển thị:

-   Trạng thái kết nối.
-   Cổng COM và tốc độ baud.
-   Chế độ điều khiển hiện tại.
-   Profile robot đang hoạt động.
-   Trạng thái chuyển động.
-   Tọa độ XYZ ước tính.
-   Góc đặt/ước tính của từng khớp.
-   Cảnh báo và lỗi.
-   Nút STOP dễ truy cập.

### 7.2. Cartesian Control

Hiển thị ô nhập XYZ, nút MOVE, các nút Jog theo trục, lựa chọn bước Jog,
tọa độ hiện tại ước tính, tọa độ mục tiêu và thông báo kết quả IK.

### 7.3. Joint Control

Hiển thị slider và ô nhập góc cho từng khớp, nút Home, Apply, Stop và
danh sách preset.

### 7.4. Robot Configuration

Giao diện chia nhóm theo hình học, khớp, servo/PWM, TCP, hệ tọa độ và
thông số chuyển động. Có nút:

-   Load Profile
-   Save
-   Save As
-   Import
-   Export
-   Restore
-   Validate
-   Apply Configuration

Các trường phải có đơn vị, mô tả, giá trị hiện tại và cảnh báo phạm vi
hợp lệ.

------------------------------------------------------------------------

## 8. Công nghệ dự kiến

  Thành phần          Công nghệ
  ------------------- ---------------------------------------
  Ngôn ngữ ứng dụng   Python
  GUI                 PySide6
  Serial              PySerial
  Tính toán           NumPy, SciPy
  Động học            Module FK/IK tự xây dựng, có kiểm thử
  Mô phỏng 3D         PyVista hoặc thư viện phù hợp
  Mô hình hình học    STL/mesh và mô hình khớp
  Cấu hình            JSON
  Firmware            Arduino C++
  Servo driver        PCA9685
  Kiểm thử            pytest

Lựa chọn thư viện 3D cuối cùng cần cân nhắc khả năng tích hợp với
PySide6, hiệu năng và việc cập nhật mô hình robot theo góc khớp.

------------------------------------------------------------------------

## 9. Cấu trúc thư mục đề xuất

``` text
EEZYbotARM_Control/
│
├── main.py
├── README.md
├── requirements.txt
│
├── config/
│   ├── profiles/
│   │   ├── EEZYbotARM_Mk2_Default.json
│   │   └── EEZYbotARM_Mk2_Calibrated.json
│   ├── app_config.json
│   └── config_schema.json
│
├── communication/
│   ├── serial_manager.py
│   ├── protocol.py
│   └── message_parser.py
│
├── robot/
│   ├── robot_model.py
│   ├── geometry.py
│   ├── forward_kinematics.py
│   ├── inverse_kinematics.py
│   ├── workspace.py
│   ├── joint_limits.py
│   └── calibration.py
│
├── controllers/
│   ├── cartesian_controller.py
│   ├── joint_controller.py
│   ├── motion_controller.py
│   └── trajectory_planner.py
│
├── visualization/
│   ├── robot_3d.py
│   ├── robot_loader.py
│   └── trajectory.py
│
├── gui/
│   ├── main_window.py
│   ├── dashboard.py
│   ├── cartesian_panel.py
│   ├── joint_panel.py
│   ├── configuration_panel.py
│   ├── calibration_panel.py
│   ├── simulation_panel.py
│   ├── settings_panel.py
│   └── logs_panel.py
│
├── firmware/
│   └── arduino_controller/
│       └── arduino_controller.ino
│
├── assets/
│   ├── meshes/
│   └── icons/
│
├── data/
│   ├── presets/
│   └── logs/
│
└── tests/
    ├── test_config.py
    ├── test_fk.py
    ├── test_ik.py
    ├── test_workspace.py
    ├── test_joint_limits.py
    ├── test_calibration.py
    └── test_communication.py
```

Đây là cấu trúc mục tiêu đề xuất; có thể điều chỉnh khi bắt đầu triển
khai nhưng phải giữ phân tách rõ giữa GUI, động học, cấu hình, giao tiếp
và firmware.

------------------------------------------------------------------------

## 10. Giao thức giao tiếp Python - Arduino

### 10.1. Nguyên tắc

-   Giao tiếp qua USB Serial.
-   Có phân tách gói tin rõ ràng, ví dụ mỗi JSON một dòng kết thúc bằng
    newline.
-   Có mã lệnh, mã phản hồi và trạng thái thực thi.
-   Có kiểm tra dữ liệu đầu vào.
-   Có timeout và xử lý mất kết nối.
-   Không gửi lệnh chuyển động mới nếu trạng thái giao tiếp không đáng
    tin cậy.
-   Firmware phải giới hạn kích thước gói tin và dùng parser phù hợp bộ
    nhớ Arduino Uno.

### 10.2. Ví dụ lệnh Joint

``` json
{
  "id": 101,
  "command": "MOVE_JOINT",
  "angles": {
    "base": 90,
    "shoulder": 75,
    "elbow": 120,
    "gripper": 30
  },
  "speed": 30
}
```

### 10.3. Ví dụ lệnh Cartesian

Có thể để máy tính giải IK rồi gửi góc khớp đến Arduino. Đây là phương
án phù hợp với Arduino Uno vì không cần triển khai toàn bộ thuật toán
động học trên vi điều khiển.

``` json
{
  "id": 102,
  "command": "MOVE_JOINT",
  "source": "CARTESIAN",
  "angles": {
    "base": 90,
    "shoulder": 75,
    "elbow": 120,
    "gripper": 30
  },
  "speed": 30
}
```

### 10.4. Ví dụ STOP

``` json
{
  "id": 103,
  "command": "STOP"
}
```

### 10.5. Ví dụ phản hồi

``` json
{
  "id": 102,
  "status": "ACCEPTED",
  "message": "Command accepted"
}
```

Các trạng thái nên phân biệt: `ACCEPTED`, `RUNNING`, `COMPLETED`,
`REJECTED`, `ERROR`, `STOPPED`.

Lệnh STOP cần được ưu tiên xử lý trong firmware. Giao thức cuối cùng
phải được định nghĩa thống nhất ở cả Python và Arduino; ví dụ trên là đề
xuất, không phải giao thức đã triển khai.

------------------------------------------------------------------------

## 11. Điều khiển chuyển động và an toàn

### 11.1. Hiệu chuẩn servo

Trước khi vận hành cần xác định cho từng servo:

-   Góc nhỏ nhất và lớn nhất an toàn.
-   Góc zero.
-   Chiều quay.
-   Xung PWM tương ứng.
-   Offset cơ khí.
-   Độ rơ và giới hạn do cơ cấu liên kết.
-   Khả năng chịu tải và tốc độ phù hợp.

### 11.2. Nội suy chuyển động

Không nên thay đổi góc servo bằng một bước nhảy lớn. Cần hỗ trợ:

-   Nội suy tuyến tính giữa góc hiện tại và góc đích.
-   Đồng bộ chuyển động nhiều khớp.
-   Giới hạn tốc độ.
-   Giới hạn gia tốc nếu khả thi.
-   Dừng hoặc hủy quỹ đạo khi có lệnh STOP.

### 11.3. Emergency Stop

-   Nút STOP phải luôn dễ tiếp cận.
-   STOP phải hủy các lệnh chuyển động đang chờ và dừng tiến trình nội
    suy.
-   Firmware phải có cơ chế ưu tiên lệnh STOP.
-   Giao diện phải hiển thị trạng thái dừng.
-   Cần thử nghiệm hành vi khi rút cáp USB, Arduino reset hoặc nguồn
    servo gặp sự cố.
-   STOP phần mềm không thay thế nút ngắt nguồn khẩn cấp phần cứng khi
    ứng dụng yêu cầu mức an toàn cao.

Không tự động cắt nguồn servo trong mọi trường hợp vì tay máy có thể tụt
do trọng lực. Phương án dừng phải được đánh giá theo cơ cấu và tải thực
tế.

### 11.4. Homing

Nếu chưa có cảm biến hành trình, không được giả định robot tự biết vị
trí Home sau khi bật nguồn. Cần có quy trình đưa về Home thủ công, chậm
và có giám sát; hoặc bổ sung cảm biến nếu cần homing tự động đáng tin
cậy.

### 11.5. Mất kết nối

Khi mất Serial:

-   Ngừng gửi lệnh mới.
-   Hiển thị cảnh báo.
-   Đưa ứng dụng về trạng thái mất kết nối.
-   Firmware cần có chính sách timeout an toàn được xác định trước.
-   Không tự động tiếp tục lệnh cũ khi kết nối lại nếu chưa có xác nhận
    của người dùng.

------------------------------------------------------------------------

## 12. Mô phỏng 3D

Mô phỏng 3D là chức năng quan trọng để kiểm tra cấu hình và chuyển động
trước khi điều khiển phần cứng.

Các chức năng:

-   Hiển thị mô hình robot.
-   Hiển thị hệ tọa độ Base và TCP.
-   Cập nhật tư thế theo góc khớp.
-   Hiển thị vị trí End Effector.
-   Hiển thị vùng làm việc ước tính.
-   Hiển thị quỹ đạo.
-   Cho phép quan sát, xoay và phóng to/thu nhỏ mô hình.
-   Cập nhật mô hình khi thay đổi thông số hình học hoặc profile.

Mô hình 3D phải dùng chung thông số hình học với FK/IK, tránh trường hợp
mô hình hiển thị một cấu hình nhưng thuật toán tính toán dùng cấu hình
khác.

Nếu có STL, cần xác định cách tách mesh theo từng khâu và gắn đúng hệ
tọa độ/khớp. STL đơn lẻ không tự chứa đầy đủ cấu trúc khớp của robot.

------------------------------------------------------------------------

## 13. Kế hoạch triển khai theo giai đoạn

  -----------------------------------------------------------------------
  Giai đoạn               Công việc               Kết quả cần đạt
  ----------------------- ----------------------- -----------------------
  Phase 0                 Khảo sát robot, đo hình Bộ thông số robot thực
                          học, xác nhận điện tử   tế

  Phase 1                 Xây dựng firmware       Điều khiển servo ổn
                          Arduino                 định

  Phase 2                 Xây dựng Serial         Máy tính giao tiếp được
                          Communication           Arduino

  Phase 3                 Xây dựng Joint Control  Điều khiển được từng
                                                  khớp và nhiều khớp

  Phase 4                 Xây dựng cấu hình và    Chỉnh sửa/lưu profile
                          hiệu chuẩn              robot

  Phase 5                 Xây dựng FK, IK và      Điều khiển theo XYZ
                          workspace               trong mô hình

  Phase 6                 Xây dựng mô phỏng 3D    Mô phỏng khớp và End
                                                  Effector

  Phase 7                 Tích hợp, kiểm thử và   Ứng dụng hoàn chỉnh
                          hoàn thiện              
  -----------------------------------------------------------------------

### Phase 0 - Khảo sát và đo đạc

-   Kiểm tra cơ cấu robot thực tế.
-   Đo chiều dài các liên kết và vị trí trục.
-   Xác định hệ tọa độ.
-   Xác định TCP.
-   Xác nhận loại servo và kênh PCA9685.
-   Xác định giới hạn cơ khí.
-   Kiểm tra nguồn và dây nối.
-   Lập bảng thông số ban đầu, đánh dấu rõ giá trị đo, giá trị giả định
    và giá trị cần hiệu chuẩn.

**Tiêu chí hoàn thành:** Có bộ thông số cơ khí/điện tử được ghi nhận và
đủ để xây dựng cấu hình robot ban đầu.

### Phase 1 - Firmware Arduino

-   Khởi tạo PCA9685.
-   Kiểm tra từng kênh servo.
-   Nhận lệnh Serial.
-   Phân tích lệnh và kiểm tra phạm vi.
-   Điều khiển từng servo và nhiều servo.
-   Hỗ trợ STOP.
-   Gửi phản hồi trạng thái.

**Tiêu chí hoàn thành:** Có thể gửi lệnh từ Serial Monitor để điều khiển
từng servo trong giới hạn an toàn.

### Phase 2 - Serial Communication

-   Quét và chọn cổng COM.
-   Kết nối/ngắt kết nối.
-   Gửi và nhận gói tin.
-   Kiểm tra ID lệnh và phản hồi.
-   Xử lý timeout, dữ liệu sai và mất kết nối.
-   Ghi log giao tiếp.

**Tiêu chí hoàn thành:** Ứng dụng Python giao tiếp ổn định với firmware
và nhận biết được lệnh thành công/thất bại.

### Phase 3 - Joint Control

-   Xây dựng slider và ô nhập góc.
-   Hiển thị giới hạn góc.
-   Điều khiển riêng từng khớp.
-   Điều khiển đồng thời nhiều khớp.
-   Thêm Home và preset.
-   Thêm STOP.

**Tiêu chí hoàn thành:** Điều khiển được bốn kênh theo cấu hình đã xác
nhận, có kiểm tra giới hạn.

### Phase 4 - Robot Configuration và Calibration

-   Xây dựng schema cấu hình.
-   Tạo profile mặc định.
-   Xây dựng màn hình chỉnh thông số.
-   Lưu/đọc/import/export JSON.
-   Hiệu chỉnh servo, PWM, offset và chiều quay.
-   Cập nhật mô hình khi thay profile.
-   Kiểm tra tính hợp lệ trước khi áp dụng.

**Tiêu chí hoàn thành:** Có thể tạo profile mới, thay đổi thông số và
chuyển đổi profile mà không sửa mã nguồn.

### Phase 5 - FK, IK và Workspace

-   Xây dựng mô hình động học theo cơ cấu thực tế.
-   Triển khai FK.
-   Kiểm thử FK bằng các tư thế mẫu.
-   Triển khai IK.
-   Xử lý nhiều nghiệm và nghiệm không hợp lệ.
-   Kiểm tra giới hạn khớp.
-   Tính toán/ước lượng workspace.
-   Kiểm thử bằng dữ liệu mô phỏng trước khi điều khiển robot thật.

**Tiêu chí hoàn thành:** Với các điểm nằm trong vùng làm việc hợp lệ, IK
tạo ra nghiệm thỏa giới hạn; FK của nghiệm đó trả về tọa độ gần mục tiêu
trong sai số cho phép đã xác định.

### Phase 6 - Mô phỏng 3D

-   Nạp mô hình mesh/STL.
-   Xây dựng cấu trúc khớp.
-   Gắn trục quay và hệ tọa độ.
-   Cập nhật mô hình theo góc khớp.
-   Hiển thị TCP và quỹ đạo.
-   Đồng bộ với profile cấu hình.

**Tiêu chí hoàn thành:** Mô hình 3D phản ánh đúng cấu hình đang hoạt
động và cập nhật nhất quán với dữ liệu động học.

### Phase 7 - Tích hợp và kiểm thử

-   Tích hợp hai chế độ điều khiển.
-   Kiểm thử chuyển đổi chế độ.
-   Kiểm thử cấu hình sai.
-   Kiểm thử giới hạn khớp và workspace.
-   Kiểm thử STOP và mất kết nối.
-   Kiểm thử chuyển động nhiều khớp.
-   So sánh tọa độ dự đoán với đo đạc thực tế.
-   Hoàn thiện hướng dẫn cài đặt và sử dụng.

**Tiêu chí hoàn thành:** Phần mềm hoạt động ổn định trong phạm vi thông
số và điều kiện vận hành đã xác nhận.

------------------------------------------------------------------------

## 14. Kiểm thử và tiêu chí nghiệm thu

### 14.1. Kiểm thử cấu hình

-   Tạo, sửa, nhân bản và xóa profile.
-   Import/export JSON.
-   Từ chối dữ liệu sai kiểu hoặc ngoài phạm vi.
-   Không áp dụng profile khi robot đang chuyển động.
-   Khôi phục được cấu hình trước đó.
-   Đảm bảo FK, IK và mô phỏng cùng dùng một profile.

### 14.2. Kiểm thử Joint Control

-   Mỗi khớp di chuyển đúng chiều.
-   Góc lệnh không vượt giới hạn.
-   Không có bước nhảy ngoài ý muốn khi thay đổi profile.
-   STOP có hiệu lực.
-   Preset được kiểm tra trước khi thực thi.

### 14.3. Kiểm thử Cartesian Control

-   FK trả về tọa độ hợp lý.
-   IK giải được các điểm mục tiêu hợp lệ.
-   Điểm ngoài workspace bị từ chối.
-   Nghiệm vượt giới hạn khớp bị từ chối.
-   FK(IK(XYZ)) nằm trong sai số cho phép.
-   Chuyển động đến mục tiêu không tạo lệnh khớp vượt giới hạn.

### 14.4. Kiểm thử giao tiếp

-   Kết nối đúng cổng.
-   Phát hiện Arduino không phản hồi.
-   Xử lý gói tin lỗi.
-   Xử lý timeout và mất kết nối.
-   Không tự phát lại lệnh chuyển động cũ sau khi kết nối lại.

### 14.5. Kiểm thử robot thật

-   Thử không tải trước.
-   Thử tốc độ thấp và vùng chuyển động nhỏ.
-   Theo dõi dòng nguồn và nhiệt độ.
-   Kiểm tra va chạm và độ rơ.
-   Tăng dần phạm vi chuyển động sau khi xác nhận an toàn.
-   Đo vị trí thực tế để đánh giá sai số.

------------------------------------------------------------------------

## 15. Rủi ro và giới hạn kỹ thuật

  -----------------------------------------------------------------------
  Rủi ro                  Ảnh hưởng               Biện pháp
  ----------------------- ----------------------- -----------------------
  Kích thước cơ khí khác  FK/IK sai               Đo thực tế và dùng
  thiết kế                                        profile

  Cơ cấu liên kết không   IK sai hoặc không có    Khảo sát cơ cấu và xây
  đúng mô hình giả định   nghiệm                  dựng mô hình phù hợp

  Servo không đạt đủ góc  Va chạm hoặc kẹt cơ khí Hiệu chuẩn giới hạn an
                                                  toàn

  Nguồn servo thiếu dòng  Reset, rung, giật       Dùng nguồn ngoài đủ
                                                  dòng

  Độ rơ và sai số lắp ráp Sai số vị trí TCP       Hiệu chuẩn nhiều tư
                                                  thế, đánh giá sai số

  Không có encoder        Không biết vị trí thực  Ghi rõ là vị trí ước
                                                  tính; bổ sung cảm biến
                                                  nếu cần

  Mất Serial              Mất điều khiển          Timeout và trạng thái
                                                  lỗi an toàn

  Cấu hình không nhất     Mô phỏng và robot thật  Dùng chung profile và
  quán                    lệch nhau               validate

  Cập nhật profile khi    Chuyển động bất ngờ     Khóa cập nhật khi đang
  đang chạy                                       chuyển động
  -----------------------------------------------------------------------

------------------------------------------------------------------------

## 16. Thứ tự ưu tiên phát triển

    Ưu tiên Chức năng                                   Mức độ
  --------- ------------------------------------------- ------------
          1 Khảo sát, đo thông số robot thực tế         Bắt buộc
          2 Firmware và điều khiển servo cơ bản         Bắt buộc
          3 Serial Communication                        Bắt buộc
          4 Joint Control                               Bắt buộc
          5 Giới hạn, hiệu chuẩn và profile cấu hình    Bắt buộc
          6 FK/IK và điều khiển XYZ                     Bắt buộc
          7 Kiểm tra workspace và an toàn chuyển động   Bắt buộc
          8 Mô phỏng 3D                                 Rất nên có
          9 Preset và lịch sử chuyển động               Nên có
         10 Lập kế hoạch quỹ đạo nâng cao               Mở rộng

**Khuyến nghị:** Không bắt đầu bằng IK hoặc giao diện 3D trước khi đo và
xác nhận cơ cấu robot. Nên hoàn thiện điều khiển từng servo, giao tiếp
và hiệu chuẩn trước; sau đó mới xây dựng FK/IK dựa trên thông số đã xác
nhận.

------------------------------------------------------------------------

## 17. Kết luận

Phần mềm được thiết kế theo kiến trúc **Python GUI + Arduino Firmware**,
gồm hai chế độ điều khiển chính: Cartesian Control và Joint Control. Hai
chế độ dùng chung Motion Controller, lớp giao tiếp phần cứng và hệ thống
kiểm tra an toàn.

Điểm quan trọng của thiết kế là hệ thống cấu hình robot có thể tùy
chỉnh. Người dùng có thể cập nhật kích thước liên kết, vị trí trục, TCP,
giới hạn khớp, chiều quay, thông số PWM và các tham số chuyển động khi
robot thực tế có sai lệch hoặc được sửa đổi cơ khí. Các thay đổi được
quản lý bằng profile JSON, có kiểm tra hợp lệ, sao lưu và hiệu chuẩn,
không cần chỉnh sửa mã nguồn cho mỗi lần thay đổi cơ cấu.

Phần mềm chỉ được xem là điều khiển Cartesian đáng tin cậy sau khi mô
hình động học được xác minh với kích thước và cơ cấu thực tế. Khi chưa
có cảm biến phản hồi, vị trí hiển thị phải được ghi rõ là giá trị ước
tính từ lệnh điều khiển.
