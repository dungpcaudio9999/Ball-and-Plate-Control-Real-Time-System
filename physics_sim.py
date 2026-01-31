import pybullet as p
import pybullet_data
import time
import math
import numpy as np
import sys
import random

# --- CẤU HÌNH VẬT LÝ "REALISTIC" ---
PLATE_SIZE = 0.4      
BALL_RADIUS = 0.025   
BALL_MASS = 0.3       

GRAVITY_FORCE = -20

LINKAGE_OFFSET = 0.15 
BASE_HEIGHT = 0.0     
SERVO_Z = 0.05        
PLATE_Z = 0.28        
CAM_HEIGHT = 0.7      

# --- PID CONFIG (TUNED CHO BÓNG NHANH) ---
# Bóng lăn nhanh (ít ma sát) cần D lớn để hãm kịp
KP = 1.0    
KD = 0.75   
TARGET_X = 0
TARGET_Y = 0
MAX_ANGLE = 0.22      

# --- BIẾN UI ---
text_ids = {"header": -1, "t_control": -1, "t_vision": -1, "t_telemetry": -1, "t_health": -1}

def get_quaternion(roll, pitch, yaw):
    return p.getQuaternionFromEuler([roll, pitch, yaw])

def get_anchor_world(plate_pos, plate_orn, local_offset):
    world_pos, _ = p.multiplyTransforms(plate_pos, plate_orn, local_offset, [0,0,0,1])
    return world_pos

def draw_scheduler_board(sim_time):
    BOARD_POS = [-0.6, 0.0, 0.6] 
    is_control_active = (sim_time % 0.01) < 0.003
    is_vision_active = (sim_time % 0.033) < 0.005
    is_telemetry_active = (sim_time % 0.05) < 0.005
    is_health_active = (sim_time % 0.1) < 0.01

    text_ids["header"] = p.addUserDebugText("STM32 RTOS SCHEDULER", [BOARD_POS[0], BOARD_POS[1], BOARD_POS[2]+0.1], textColorRGB=[1, 1, 1], textSize=1.5, replaceItemUniqueId=text_ids["header"])
    
    col = [0, 1, 0] if is_control_active else [0.2, 0.2, 0.2]
    status = "[RUNNING]" if is_control_active else "[ IDLE  ]"
    text_ids["t_control"] = p.addUserDebugText(f"T1-T3: CONTROL (10ms) {status}", [BOARD_POS[0], BOARD_POS[1], BOARD_POS[2]], textColorRGB=col, textSize=1.2, replaceItemUniqueId=text_ids["t_control"])

    col = [1, 1, 0] if is_vision_active else [0.2, 0.2, 0.2]
    status = "[ DMA RX]" if is_vision_active else "[ WAIT  ]"
    text_ids["t_vision"] = p.addUserDebugText(f"T4: VISION DMA (~33ms) {status}", [BOARD_POS[0], BOARD_POS[1], BOARD_POS[2]-0.05], textColorRGB=col, textSize=1.2, replaceItemUniqueId=text_ids["t_vision"])

    col = [0, 0.5, 1] if is_telemetry_active else [0.2, 0.2, 0.2]
    text_ids["t_telemetry"] = p.addUserDebugText(f"T5: LOGGING  (50ms)", [BOARD_POS[0], BOARD_POS[1], BOARD_POS[2]-0.10], textColorRGB=col, textSize=1.2, replaceItemUniqueId=text_ids["t_telemetry"])

    col = [1, 0, 0] if is_health_active else [0.2, 0.2, 0.2]
    text_ids["t_health"] = p.addUserDebugText(f"T6: HEALTH   (100ms)", [BOARD_POS[0], BOARD_POS[1], BOARD_POS[2]-0.15], textColorRGB=col, textSize=1.2, replaceItemUniqueId=text_ids["t_health"])

def main():
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    
    # [REALISTIC] Trọng lực 1.5G (đủ nhanh nhưng vẫn kiểm soát được)
    p.setGravity(0, 0, GRAVITY_FORCE)
    
    p.resetDebugVisualizerCamera(cameraDistance=1.3, cameraYaw=0, cameraPitch=-15, cameraTargetPosition=[-0.2,0,0.4])
    p.loadURDF("plane.urdf")

    # Khung & Cơ khí
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=[0.2, 0.2, 0.02], rgbaColor=[0.1, 0.1, 0.1, 1]), basePosition=[0, 0, 0.02])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_CYLINDER, radius=0.01, length=0.25, rgbaColor=[0.3, 0.3, 0.3, 1]), basePosition=[0, 0, 0.125])
    
    POLE_X = -0.35 
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_CYLINDER, radius=0.015, length=CAM_HEIGHT+0.05, rgbaColor=[0.5, 0.5, 0.5, 1]), basePosition=[POLE_X, 0, (CAM_HEIGHT+0.05)/2])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=[abs(POLE_X)/2, 0.015, 0.015], rgbaColor=[0.5, 0.5, 0.5, 1]), basePosition=[POLE_X/2, 0, CAM_HEIGHT+0.025])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=[0.05, 0.05, 0.01], rgbaColor=[0.2, 0.2, 0.2, 1]), basePosition=[POLE_X, 0, 0.01])

    # Bàn
    colBox = p.createCollisionShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.005])
    visBox = p.createVisualShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.005], rgbaColor=[0, 0.6, 1, 0.8])
    plateId = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=colBox, baseVisualShapeIndex=visBox, basePosition=[0, 0, PLATE_Z])
    
    # [REALISTIC] Bàn cứng, ma sát trượt vừa phải
    p.changeDynamics(plateId, -1, lateralFriction=0.6, restitution=0.5)

    # Bóng
    colBall = p.createCollisionShape(p.GEOM_SPHERE, radius=BALL_RADIUS)
    visBall = p.createVisualShape(p.GEOM_SPHERE, radius=BALL_RADIUS, rgbaColor=[0.8, 0, 0, 1]) 
    ballId = p.createMultiBody(baseMass=BALL_MASS, baseCollisionShapeIndex=colBall, baseVisualShapeIndex=visBall, basePosition=[0.05, 0.05, 0.4])
    
    # [QUAN TRỌNG - FIX LĂN CHẬM]
    # rollingFriction = 0.001: Ma sát lăn cực nhỏ (như bi sắt trên kính)
    # linearDamping = 0.0: Không bị cản gió, bảo toàn vận tốc
    p.changeDynamics(ballId, -1, lateralFriction=0.5, rollingFriction=0.001, spinningFriction=0.001, restitution=0.5, linearDamping=0.0, angularDamping=0.0)

    # ESP32-CAM & Servo
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02, 0.015, 0.005], rgbaColor=[0, 0, 0, 1]), basePosition=[0, 0, CAM_HEIGHT])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_CYLINDER, radius=0.008, length=0.01, rgbaColor=[0.8, 0.8, 0.8, 1]), basePosition=[0, 0, CAM_HEIGHT-0.005], baseOrientation=p.getQuaternionFromEuler([1.57, 0, 0]))
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=p.createVisualShape(p.GEOM_CYLINDER, radius=0.002, length=0.05, rgbaColor=[0.1,0.1,0.1,1]), basePosition=[0,0,CAM_HEIGHT+0.025])
    p.addUserDebugLine([0,0,CAM_HEIGHT], [0,0,PLATE_Z], [1,0,0], 1)

    servoBodyInfo = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02, 0.03, 0.02], rgbaColor=[0.2, 0.2, 0.2, 1])
    servoHornInfo = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.005, 0.03, 0.002], rgbaColor=[1, 1, 1, 1])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=servoBodyInfo, basePosition=[LINKAGE_OFFSET, 0, SERVO_Z])
    servoX_HornId = p.createMultiBody(baseMass=0, baseVisualShapeIndex=servoHornInfo, basePosition=[LINKAGE_OFFSET+0.025, 0, SERVO_Z])
    p.createMultiBody(baseMass=0, baseVisualShapeIndex=servoBodyInfo, basePosition=[0, LINKAGE_OFFSET, SERVO_Z])
    servoY_HornId = p.createMultiBody(baseMass=0, baseVisualShapeIndex=servoHornInfo, basePosition=[0, LINKAGE_OFFSET+0.025, SERVO_Z])

    prev_error_x = 0; prev_error_y = 0; step_counter = 0; sim_time = 0.0

    print("\n--- MÔ PHỎNG VẬT LÝ THỰC TẾ (REALISTIC MODE) ---")
    print("PHYSICS: Low Friction, No Damping (Bóng lăn bon bon)")
    print("-" * 60)

    while p.isConnected():
        keys = p.getKeyboardEvents()
        if ord('r') in keys and keys[ord('r')] & p.KEY_WAS_TRIGGERED:
            p.resetBasePositionAndOrientation(ballId, [0, 0, 0.4], [0,0,0,1])
            p.resetBaseVelocity(ballId, [0, 0, 0], [0, 0, 0])
            prev_error_x = 0; prev_error_y = 0

        draw_scheduler_board(sim_time)
        sim_time += (1.0/240.0)

        pos, _ = p.getBasePositionAndOrientation(ballId)
        bx, by = pos[0], pos[1] 
        ex = TARGET_X - bx; roll_cmd = (KP * ex + KD * (ex - prev_error_x))
        ey = TARGET_Y - by; pitch_cmd = -(KP * ey + KD * (ey - prev_error_y))
        roll_cmd = max(min(roll_cmd, MAX_ANGLE), -MAX_ANGLE)
        pitch_cmd = max(min(pitch_cmd, MAX_ANGLE), -MAX_ANGLE)
        prev_error_x = ex; prev_error_y = ey

        plate_orn = get_quaternion(pitch_cmd, roll_cmd, 0)
        p.resetBasePositionAndOrientation(plateId, [0, 0, PLATE_Z], plate_orn)
        p.resetBasePositionAndOrientation(servoX_HornId, [LINKAGE_OFFSET+0.025, 0, SERVO_Z], get_quaternion(0, pitch_cmd, 0))
        p.resetBasePositionAndOrientation(servoY_HornId, [0, LINKAGE_OFFSET+0.025, SERVO_Z], get_quaternion(roll_cmd, 0, 0))

        anchor_pitch = get_anchor_world([0,0,PLATE_Z], plate_orn, [LINKAGE_OFFSET, 0, -0.01])
        anchor_roll  = get_anchor_world([0,0,PLATE_Z], plate_orn, [0, LINKAGE_OFFSET, -0.01])
        tip_x = [LINKAGE_OFFSET + 0.025, 0.03 * math.sin(-pitch_cmd), SERVO_Z + 0.03 * math.cos(-pitch_cmd)]
        tip_y = [0.03 * math.sin(roll_cmd), LINKAGE_OFFSET + 0.025, SERVO_Z + 0.03 * math.cos(roll_cmd)]
        p.addUserDebugLine(tip_x, anchor_pitch, [0, 1, 0], lineWidth=2, lifeTime=0.1)
        p.addUserDebugLine(tip_y, anchor_roll,  [1, 1, 0], lineWidth=2, lifeTime=0.1)

        step_counter += 1
        if step_counter % 20 == 0:
            ball_x_cm = bx * 100; ball_y_cm = by * 100
            srv_angle_x = 90 + math.degrees(pitch_cmd); srv_angle_y = 90 + math.degrees(roll_cmd)
            sys.stdout.write(f"\r[SYSTEM] Ball: ({ball_x_cm:5.1f}, {ball_y_cm:5.1f}) cm | Servo: ({srv_angle_x:5.1f}, {srv_angle_y:5.1f})   ")
            sys.stdout.flush()

        p.stepSimulation()
        time.sleep(1./240.)

if __name__ == "__main__":
    main()