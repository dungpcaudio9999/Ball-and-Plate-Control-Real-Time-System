import pybullet as p
import pybullet_data
import time
import math
import numpy as np

# --- CẤU HÌNH HỆ THỐNG ---
PLATE_SIZE = 0.4    # Bàn rộng 40cm
BALL_RADIUS = 0.02  # Bóng 2cm
BALL_MASS = 0.05    # Nặng 50g

# --- CẤU HÌNH PID (ĐÃ TĂNG SỨC MẠNH) ---
# Nếu bóng vẫn rơi, đại ca tăng KP lên chút nữa (vd: 0.8)
KP = 0.65  
KD = 0.35
TARGET_X = 0
TARGET_Y = 0

# Giới hạn góc nghiêng bàn (Radian) - Khoảng 12 độ
MAX_ANGLE = 0.22 

def get_quaternion_from_euler(roll, pitch, yaw):
    return p.getQuaternionFromEuler([roll, pitch, yaw])

def main():
    # 1. Khởi tạo môi trường
    physicsClient = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.8)
    
    # Tạo mặt đất
    planeId = p.loadURDF("plane.urdf")

    # 2. Tạo cái bàn (Plate)
    colBoxId = p.createCollisionShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.005])
    visualShapeId = p.createVisualShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.005], rgbaColor=[0, 0.5, 1, 1])
    
    # Bàn là vật Kinematic (khối lượng = 0) để ta điều khiển nó hoàn toàn
    plateId = p.createMultiBody(baseMass=0,
                                baseCollisionShapeIndex=colBoxId,
                                baseVisualShapeIndex=visualShapeId,
                                basePosition=[0, 0, 0.5])

    # 3. Tạo quả bóng (Ball)
    colSphereId = p.createCollisionShape(p.GEOM_SPHERE, radius=BALL_RADIUS)
    visualSphereId = p.createVisualShape(p.GEOM_SPHERE, radius=BALL_RADIUS, rgbaColor=[1, 0, 0, 1])
    
    ballId = p.createMultiBody(baseMass=BALL_MASS,
                               baseCollisionShapeIndex=colSphereId,
                               baseVisualShapeIndex=visualSphereId,
                               basePosition=[0.05, 0.05, 0.6]) # Thả lệch tâm tí cho nó chạy

    # [FIX] Bóng không bị ngủ (đứng im vô lý)
    p.changeDynamics(ballId, -1, lateralFriction=0.5, rollingFriction=0.005, restitution=0.7, activationState=p.ACTIVATION_STATE_DISABLE_SLEEPING)

    # Biến lưu trạng thái PID
    prev_error_x = 0
    prev_error_y = 0
    
    print("------------------------------------------------")
    print("MÔ PHỎNG BALL & PLATE PID")
    print("------------------------------------------------")
    print(">> Nhấn phím 'R' để đặt lại bóng về giữa")
    print(">> Dùng chuột kéo bóng để quấy rối hệ thống")
    print("------------------------------------------------")

    # --- VÒNG LẶP CHÍNH ---
    while p.isConnected():
        # Xử lý phím tắt (Reset)
        keys = p.getKeyboardEvents()
        if ord('r') in keys and keys[ord('r')] & p.KEY_WAS_TRIGGERED:
            # Reset vị trí và vận tốc bóng
            p.resetBasePositionAndOrientation(ballId, [0, 0, 0.6], [0,0,0,1])
            p.resetBaseVelocity(ballId, [0, 0, 0], [0, 0, 0])
            prev_error_x = 0
            prev_error_y = 0
            print(">> Đã Reset bóng!")

        # A. Lấy tọa độ bóng
        ballPos, ballOrn = p.getBasePositionAndOrientation(ballId)
        ball_x = ballPos[0]
        ball_y = ballPos[1]
        
        # B. Tính toán PID
        # -----------------------------------------------------------
        # QUAN TRỌNG: CHIỀU ĐIỀU KHIỂN
        # Nếu bóng lăn ra xa mà bàn không cản lại -> Thêm dấu trừ (-) vào công thức
        # -----------------------------------------------------------
        
        # Trục X (Roll - Nghiêng trái phải)
        error_x = TARGET_X - ball_x
        d_x = error_x - prev_error_x
        # Thử nghiệm: Nếu thấy sai chiều thì thêm dấu trừ: -(KP...)
        roll_cmd = -(KP * error_x + KD * d_x) 

        # Trục Y (Pitch - Nghiêng trước sau)
        error_y = TARGET_Y - ball_y
        d_y = error_y - prev_error_y
        # Thử nghiệm: Nếu thấy sai chiều thì thêm dấu trừ: -(KP...)
        pitch_cmd = (KP * error_y + KD * d_y)

        # C. Giới hạn góc (Saturation) để bóng không bay ra ngoài
        roll_cmd = max(min(roll_cmd, MAX_ANGLE), -MAX_ANGLE)
        pitch_cmd = max(min(pitch_cmd, MAX_ANGLE), -MAX_ANGLE)

        prev_error_x = error_x
        prev_error_y = error_y

        # D. Điều khiển bàn quay
        new_orn = get_quaternion_from_euler(pitch_cmd, roll_cmd, 0)
        p.resetBasePositionAndOrientation(plateId, [0, 0, 0.5], new_orn)

        # E. Bước nhảy vật lý
        p.stepSimulation()
        time.sleep(1./240.) # Giữ tốc độ thực tế

if __name__ == "__main__":
    main()