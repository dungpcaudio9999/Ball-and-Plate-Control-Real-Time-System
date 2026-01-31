# Hệ thống điều khiển mặt phẳng cân bằng
## Ball and Plate Control Real-time System

**Môn học:** Các hệ thống thời gian thực (ET210)  
**Giảng viên hướng dẫn:** PGS.TS Đỗ Trọng Tuấn

### Nhóm sinh viên thực hiện (Nhóm 9):
- **Phạm Chí Dũng** (20200106) – Trưởng nhóm / Control Algorithm
- **Nguyễn Hoàng Nam** (20210617) – Hardware & IOT
- **Lê Quang Huy** (20213615) – Vision Developer

---

# Hướng dẫn Chạy Dự Án Cân Bằng Bóng (Balance Ball)

Tài liệu này hướng dẫn cách thiết lập và chạy dự án nhúng STM32 và mô phỏng vật lý Python.

## 1. Phần Nhúng (STM32)

Dự án được cấu hình cho vi điều khiển **STM32F411CEUx** sử dụng **STM32CubeIDE**.

### Yêu cầu:
- **STM32CubeIDE** (phiên bản mới nhất khuyến nghị).
- Phần cứng: Kit STM32F411CEU6 (Black Pill) hoặc tương đương.

### Các bước thực hiện:

1.  **Mở dự án:**
    - Khởi động STM32CubeIDE.
    - Chọn `File` > `Open Projects from File System...`.
    - Tại mục **Import source**, chọn nút `Directory...` và trỏ đến thư mục chứa dự án `balence_ball_mx`.
    - Nhấn `Finish` để import.

2.  **Cấu hình & Build:**
    - Nếu cần thay đổi cấu hình phần cứng (GPIO, Timer, UART...), mở file `balence_ball_mx.ioc` để chỉnh trong giao diện đồ họa STM32CubeMX, sau đó nhấn nút **Save** (hoặc Project > Generate Code) để cập nhật code.
    - Để biên dịch: Chọn menu `Project` > `Build Project` (hoặc nhấn Ctrl+B). Đảm bảo không có lỗi (Errors).

3.  **Nạp Code & Debug:**
    - Kết nối mạch STM32 với máy tính qua mạch nạp (ST-Link).
    - Nhấn nút **Run** (biểu tượng Play màu xanh) hoặc **Debug** (biểu tượng con bọ) trên thanh công cụ.
    - Chọn cấu hình Debug phù hợp (thường là mặc định `.launch` file đã có sẵn).
    - Code sẽ được nạp xuống mạch và bắt đầu chạy.

---

## 2. Mô Phỏng Vật Lý (Python)

File `physics_sim.py` sử dụng thư viện **PyBullet** để mô phỏng hệ thống bàn cân bằng bóng và giao tiếp/hiển thị trạng thái.

### Yêu cầu:
- **Python 3.x** đã được cài đặt.
- Các thư viện Python cần thiết: `pybullet`, `numpy`.

### Các bước thực hiện:

1.  **Cài đặt thư viện:**
    Mở terminal (CMD/PowerShell/VS Code terminal) tại thư mục dự án và chạy lệnh sau để cài đặt các thư viện phụ thuộc:

    ```bash
    pip install pybullet numpy
    ```

2.  **Chạy mô phỏng:**
    Tại terminal, chạy lệnh sau:

    ```bash
    python physics_sim.py
    ```

### Hướng dẫn sử dụng trong mô phỏng:
- Cửa sổ đồ họa PyBullet sẽ hiện lên với mô hình bàn và bóng.
- **Phím `r`**: Reset vị trí bóng về giữa và vận tốc về 0 (như code dòng 121 `if ord('r') in keys...`).
- Terminal sẽ in ra thông tin tọa độ bóng và góc Servo theo định kỳ.

---

## Cấu trúc thư mục chính:
- `balence_ball_mx.ioc`: File cấu hình STM32CubeMX.
- `Core/Src`: Chứa mã nguồn chính (main.c, freertos.c, stm32f4xx_it.c...).
- `Core/Inc`: Chứa các file header.
- `physics_sim.py`: Mã nguồn mô phỏng Python.
- `Drivers`, `Middlewares`: Thư viện HAL và FreeRTOS.

---

## 3. Camera Xử Lý Ảnh (ESP32-CAM)

Thư mục `Realtime_esp32_cam` chứa mã nguồn cho module ESP32-CAM để phát hiện bóng và gửi tọa độ.

### Cấu hình phần cứng:
- **Module:** AI Thinker ESP32-CAM.
- **Kết nối UART** (với STM32):
  - ESP32 TX (Pin 14 hoặc 1) -> STM32 RX (PA10).
  - ESP32 RX (Pin 13 hoặc 3) -> STM32 TX (PA9).
  - Chung GND.
- **Nạp Code:** Cần nối IO0 xuống GND khi reset để vào chế độ nạp.

### Yêu cầu phần mềm:
- **Arduino IDE** (đã cài đặt **ESP32 Board Manager** phiên bản mới nhất).
- Thư viện cần thiết:
  - `Blynk` (nếu dùng tính năng IoT).

### Các bước thực hiện:

1.  **Cài đặt Board ESP32:**
    - Trong Arduino IDE, vào `Tools` > `Board` > `ESP32 Arduino` > chọn `AI Thinker ESP32-CAM`.
    - Các thông số khuyến nghị:
      - CPU Frequency: 240MHz.
      - Flash Mode: QIO.
      - Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS).

2.  **Cấu hình Code (`Realtime_esp32_cam.ino`):**
    - Mở file `.ino`.
    - **WiFi**: Chỉnh sửa `WIFI_SSID` và `WIFI_PASSWORD` (dòng 81-82) cho phù hợp với mạng của bạn.
    - **Blynk**: Nếu dùng Blynk, cập nhật `BLYNK_TEMPLATE_ID`, `BLYNK_TEMPLATE_NAME` và `BLYNK_AUTH_TOKEN` ở đầu file.
    - **Server**: Kiểm tra địa chỉ `HTTP_SERVER_URL` nếu bạn chạy Server Python riêng.

3.  **Nạp Code:**
    - Kết nối ESP32-CAM với máy tính qua mạch chuyển USB-TTL (FTDI).
    - Nối chân **GPIO0** xuống **GND**.
    - Nhấn nút Reset trên ESP32.
    - Nhấn nút **Upload** trên Arduino IDE.
    - Sau khi nạp xong, **ngắt kết nối GPIO0 khỏi GND** và nhấn Reset để chạy.

4.  **Chạy Server Python (Tùy chọn):**
    Nếu muốn nhận dữ liệu qua WiFi/HTTP để vẽ biểu đồ hoặc debug:
    - Cài đặt thư viện Flask: `pip install flask`
    - Chạy server: `python Server.py`
    - Server sẽ lắng nghe tại cổng 5000 và lưu dữ liệu vào `ball_positions.csv`.

