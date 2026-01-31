#include "app_control.h"
#include "filters.h"
#include "global.h"
#include "pid.h"
#include "mpu6050.h"
#include "servo_driver.h"
#include "storage.h"
#include "safety.h"
#include "kinematics.h" // Added kinematics header
#include <math.h>

// Khai báo biến thực tế
PID_Config_t pidPosX, pidPosY;      
PID_Config_t pidAngleX, pidAngleY;  
SystemState_t g_sysState;

// [FILTER STATES]
static float filt_ball_x = CENTER_X;
static float filt_ball_y = CENTER_Y;

// Hàm kẹp giá trị (Để bảo vệ Servo không quay quá đà gây nóng)
float Constrain(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

void App_Control_Init(void) {
    // 1. Load tham số (Nếu chưa có thì gán cứng để test)
    Storage_Load_PID(&pidPosX, &pidPosY, &pidAngleX, &pidAngleY);
    
    // Gán thử giá trị test nếu load ra 0 (để test servo lắc)
    // Gán thử giá trị mặc định nếu load ra 0 (Cấu hình "Khởi đầu an toàn")
    // [TUNING NOTE]
    // Do Mechanical Gain = 5.0 (Tay đòn ngắn), Servo quay rất mạnh.
    // -> Giảm Kp của góc xuống thấp để tránh dao động (Oscillation).
    
    // [IMPORTANT FIX]
    // FORCE OVERWRITE OLD VALUES FROM FLASH
    
    // Angle PID (Inner Loop) - [TUNING 5] Stronger Response
    pidAngleX.Kp = 0.40f;  // 0.25 -> 0.40
    pidAngleX.Ki = 0.0f;
    pidAngleX.Kd = 0.10f; // More D to damp the stronger P
    
    pidAngleY.Kp = 0.40f;
    pidAngleY.Ki = 0.0f;
    pidAngleY.Kd = 0.10f;
    
    // Position PID (Outer Loop)
    pidPosX.Kp = 0.10f;   // 0.04 -> 0.10 (Nhạy hơn nhiều)
    pidPosX.Ki = 0.005f; 
    pidPosX.Kd = 1.0f;
    pidPosX.outMin = -12.0f; // Mở rộng góc nghiêng +/- 12
    pidPosX.outMax = 12.0f;

    pidPosY.Kp = 0.10f; 
    pidPosY.Ki = 0.005f;
    pidPosY.Kd = 1.0f;
    pidPosY.outMin = -12.0f;
    pidPosY.outMax = 12.0f;
    
    // Save these new safe values to Flash so next time we can tune from here
    // Storage_Save_PID(&pidPosX, &pidPosY, &pidAngleX, &pidAngleY); // Optional auto-save

    // 2. Init Drivers
    MPU6050_Init_Hw();
    
    // [FIX 9] Calib Gyro để chống trôi (Drift)
    // Lưu ý: Lúc này phải để robot đứng yên tuyệt đối
    MPU6050_Calibrate_Gyro();

    Servo_Init_Start();
    
    // [REF ALIGN] Set Slew Rate Limit (Max speed in degrees/sec)
    // 60 deg/0.16sec = ~375 deg/sec is fast servo speed.
    // Limit to 300 deg/sec to reduce jitter.
    pidAngleX.maxChangePerSec = 300.0f;
    pidAngleY.maxChangePerSec = 300.0f;

    // [FIX 4] Kích hoạt cờ hệ thống
    g_sysState.system_ready = true;      
    g_sysState.is_ball_detected = false;   // Default: No ball until Camera says so
    g_sysState.ball_x_meas = CENTER_X; // 160
    g_sysState.ball_y_meas = CENTER_Y; // 120

    // Về giữa
    Servo_Set_Angle(1, 90);
    Servo_Set_Angle(2, 90);
}

// [BLYNK TUNING]
// Update PID parameters for BOTH Angle PIDs (Inner Loop)
// Outer loop PIDs (Position) are usually fixed or less critical.
void App_Control_UpdatePID(float kp, float ki, float kd) {
    // Tuning the Inner Loop (Angle) is most important for stability
    pidAngleX.Kp = kp;
    pidAngleX.Ki = ki;
    pidAngleX.Kd = kd;
    
    pidAngleY.Kp = kp;
    pidAngleY.Ki = ki;
    pidAngleY.Kd = kd;
    
    // Optional: Reset Integral to prevent jump
    pidAngleX.integral = 0;
    pidAngleY.integral = 0;
}

void App_Control_Loop(void) {
    // 1. Đọc IMU
    MPU6050_Read_Process();

    // 2. Safety (Tạm thời comment dòng return để test Servo)
    Safety_Check();
    // if (g_sysState.safety_cutout) return; // <--- MỞ LẠI KHI ĐÃ CHẠY NGON

    // --- [IDLE STATE LOGIC] ---
    
    // [MANUAL SWITCH]
    // 0: Auto (Sensor Mode) - Wait for Camera
    // 1: Force Active - Run PID as if ball is present (for testing)
    #define TEST_MODE_FORCE_ACTIVE 1
    
    bool active_mode = g_sysState.is_ball_detected;
    
    #if TEST_MODE_FORCE_ACTIVE
    // [FIX USER REQUEST]
    // Chế độ này bây giờ sẽ:
    // 1. Kích hoạt PID chạy luôn.
    // 2. KHÓA MỤC TIÊU là bóng đang ở giữa (160, 120).
    // => Giúp test xem Servo/MPU có hoạt động ổn định không, bỏ qua nhiễu Camera.
    active_mode = true;
    // Note: Do not write to global g_sysState here to avoid fighting with ISR.
    // We will use local variables below.
    #endif

    if (active_mode) {
        // [ACTIVE MODE] Ball Detected -> Balance It
        
        // Use local variable to avoid Race Condition with UART ISR
        float raw_ball_x = g_sysState.ball_x_meas;
        float raw_ball_y = g_sysState.ball_y_meas;
        
        #if TEST_MODE_FORCE_ACTIVE
        // FORCE INPUT TO CENTER (Total Isolation)
        raw_ball_x = CENTER_X;
        raw_ball_y = CENTER_Y;
        #endif
        
        // 1. Position PID
        // [TUNING 3] Input Slew Rate Limiter (Chống sốc)
        // [TUNING 4] Tăng giới hạn lên 20px (để bắt kịp bóng rơi nhanh)
        float dx = raw_ball_x - filt_ball_x;
        float dy = raw_ball_y - filt_ball_y;
        
        dx = Constrain(dx, -20.0f, 20.0f);
        dy = Constrain(dy, -20.0f, 20.0f);
        
        float safe_x = filt_ball_x + dx;
        float safe_y = filt_ball_y + dy;

        // [TUNING 4] Tăng Alpha lên 0.6 (Phản ứng nhanh hơn)
        Filter_EMA(safe_x, &filt_ball_x, 0.6f);
        Filter_EMA(safe_y, &filt_ball_y, 0.6f);

        // [TRAJECTORY GENERATOR]
        // 0: Off, 1: Circle, 2: Figure-8
        #define TRAJ_MODE 0 
        
        float target_x = CENTER_X;
        float target_y = CENTER_Y;

        #if TRAJ_MODE > 0
        static float traj_phase = 0.0f;
        traj_phase += 0.015f; // Speed
        if (traj_phase > 6.283f) traj_phase = 0;
        
        float radius = 40.0f; // ~5cm

        if (TRAJ_MODE == 1) {
            // Circle: x=cos, y=sin
            target_x = CENTER_X + radius * cosf(traj_phase);
            target_y = CENTER_Y + radius * sinf(traj_phase);
        } 
        else if (TRAJ_MODE == 2) {
            // Figure-8 (Lissajous): x=sin(t), y=sin(2t)
            target_x = CENTER_X + radius * sinf(traj_phase);
            target_y = CENTER_Y + radius * sinf(2.0f * traj_phase) * 0.5f; // Scale Y to fix aspect
        }
        #endif

        g_sysState.roll_target = PID_Compute(&pidPosX, target_x, filt_ball_x);
        g_sysState.pitch_target = PID_Compute(&pidPosY, target_y, filt_ball_y);
        
        // 2. Angle PID
        float servo_adj_x = PID_Compute(&pidAngleX, g_sysState.roll_target, g_sysState.roll_meas);
        float servo_adj_y = PID_Compute(&pidAngleY, g_sysState.pitch_target, g_sysState.pitch_meas);

        // 3. Kinematics & Mixing
        float total_roll = g_sysState.roll_target + servo_adj_x;
        float total_pitch = g_sysState.pitch_target + servo_adj_y;

        Kinematics_Calc_Servo_Angles(total_pitch, total_roll);
        
        float raw_x = g_sysState.servo_x_angle;
        float raw_y = g_sysState.servo_y_angle;

        // 4. Constraints
        float new_servo_x = Constrain(raw_x, 45.0f, 135.0f);
        float new_servo_y = Constrain(raw_y, 45.0f, 135.0f);

        // 5. Output
        g_sysState.servo_x_angle = new_servo_x;
        g_sysState.servo_y_angle = new_servo_y;
        
    } else {
        // [IDLE MODE] No Ball -> Return to Home (Balance/Center)
        
        // Reset Control Targets
        g_sysState.roll_target = 0;
        g_sysState.pitch_target = 0;
        
        // Reset PIDs to prevent windup when re-activating
        PID_Reset(&pidPosX); PID_Reset(&pidPosY);
        PID_Reset(&pidAngleX); PID_Reset(&pidAngleY);
        
        // Reset Filters
        filt_ball_x = CENTER_X;
        filt_ball_y = CENTER_Y;
        
        // Force Servos to Center (90 degrees)
        g_sysState.servo_x_angle = 90.0f;
        g_sysState.servo_y_angle = 90.0f;
    }

    // [DEBUG MODE] Bật chế độ này để kiểm tra chiều quay Servo
    // [DEBUG MODE] Bật chế độ này để kiểm tra chiều quay Servo
    #define DIRECT_SERVO_TEST 
    #ifdef DIRECT_SERVO_TEST
    // [HARDWARE TEST] Servo Sweep
    // Quét liên tục từ 45 -> 135 -> 45 để kiểm tra dây kết nối
    static float sweep_angle = 90.0f;
    static float sweep_dir = 1.0f;
    
    sweep_angle += sweep_dir * 0.5f; // Tốc độ quét
    if (sweep_angle > 135.0f) sweep_dir = -1.0f;
    if (sweep_angle < 45.0f) sweep_dir = 1.0f;
    
    g_sysState.servo_x_angle = sweep_angle;
    g_sysState.servo_y_angle = sweep_angle;
    #endif

    Servo_Set_Angle(1, g_sysState.servo_x_angle);
    Servo_Set_Angle(2, g_sysState.servo_y_angle);
}