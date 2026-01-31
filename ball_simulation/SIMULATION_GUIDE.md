# Hướng Dẫn & Giải Thích Hệ Thống Mô Phỏng (Simulation Guide)

Tài liệu này giải thích cấu trúc mã nguồn mô phỏng và phân tích các đặc tính Thời gian thực (Real-Time) của nó.

## 1. Cấu Trúc File
Trong thư mục `ball_simulation/`:

### A. `main_simulation.py` (File Chính)
*   **Vai trò:** Là chương trình chính (Entry Point).
*   **Chức năng:**
    *   Khởi tạo môi trường vật lý (PyBullet).
    *   Vẽ các đối tượng 3D: Bàn, Bóng, Servo, Camera, Linkages.
    *   **Vòng lặp điều khiển:** Chạy vòng lặp vô tận mô phỏng hoạt động của vi điều khiển.
    *   **HUD:** Hiển thị thông số và sơ đồ luồng dữ liệu (Data Flow) lên màn hình.

### B. `pid_controller.py` (Thuật toán)
*   **Vai trò:** Thư viện điều khiển PID.
*   **Đặc điểm:** Được port (chuyển đổi) 1:1 từ file C gốc (`pid.c`) của Firmware STM32. Sử dụng cùng công thức tính toán và logic giới hạn (clamping) để đảm bảo kết quả mô phỏng giống thực tế nhất.

### C. `system_config.py` (Cấu hình)
*   **Vai trò:** Chứa các hằng số hệ thống.
*   **Nội dung:**
    *   `DT_SEC = 0.01`: Chu kỳ lấy mẫu 10ms (100Hz).
    *   `PLATE_SIZE`: Kích thước bàn.
    *   Các giới hạn góc quay Servo.

### D. `physics_sim.py` (Cũ)
*   **Vai trò:** File nháp ban đầu. Có thể bỏ qua hoặc dùng để test nhanh các API vật lý mới mà không lo hỏng file chính.

---

## 2. Phân Tích Tính Chất Thời Gian Thực (Real-Time Characteristics)

Mặc dù Python chạy trên Windows là **Soft Real-Time**, nhưng đoạn code mô phỏng này được viết để **minh họa (demonstrate)** các nguyên lý cốt lõi của một hệ thống **Hard Real-Time** (như trên STM32):

### A. Tính Tất Định về Thời Gian (Temporal Determinism)
Trong hệ thống RTOS, mọi thứ phải chạy theo nhịp cố định.
*   **Code mô phỏng:** 
    ```python
    p.setTimeStep(DT_SEC) # DT_SEC = 0.01s (10ms)
    ```
    Dòng này ép Physics Engine tính toán thế giới vật lý với bước nhảy cứng là 10ms, bất chấp máy tính của bạn mạnh hay yếu. Điều này đảm bảo **tính tất định (Determinism)**: Chạy 1000 lần thì quỹ đạo bóng vẫn y hệt nhau (nếu không có nhiễu ngẫu nhiên).

### B. Kiến Trúc Kích Hoạt Theo Thời Gian (Time-Triggered Architecture)
Hệ thống không chạy "càng nhanh càng tốt" (Best effort) mà chạy "đúng nhịp".
*   **Code mô phỏng:**
    ```python
    # Sync with Real Time
    elapsed = time.time() - start_time
    if elapsed < DT_SEC:
        time.sleep(DT_SEC - elapsed)
    ```
    Đoạn này mô phỏng cơ chế ngắt thời gian (**Timer Interrupt**) trên vi điều khiển. Nếu xử lý xong sớm, CPU sẽ "ngủ" chờ đến nhịp 10ms tiếp theo, đảm bảo tần số điều khiển luôn ổn định ở 100Hz.

### C. Lập Lịch Tác Vụ (Task Scheduling & Deadlines)
Màn hình HUD (bên phải) minh họa rõ ràng khái niệm **Time Slot**:
*   **0-3ms (Sensor)**: Slot dành cho việc đọc ADC/IMU.
*   **3-6ms (PID)**: Slot dành cho tính toán.
*   **6-10ms (Actuator)**: Slot dành để xuất PWM.
-> Nếu một tác vụ (ví dụ PID) tính toán quá lâu lấn sang slot của Actuator, hệ thống thực tế sẽ bị **vỡ Deadline (Deadline Miss)**. Mô phỏng giúp bạn nhìn thấy dòng chảy này trực quan.
