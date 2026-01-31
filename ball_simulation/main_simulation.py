# main_simulation.py
import pybullet as p
import pybullet_data
import time
import math
import numpy as np

# Import our custom modules
from system_config import *
from pid_controller import PID_Config


# VISUAL CONSTANTS
CAMERA_HEIGHT = 0.8
BASE_HEIGHT = 0.2
SERVO_OFFSET_X = 0.1
SERVO_OFFSET_Y = 0.1

def get_quaternion_from_euler(roll, pitch, yaw):
    return p.getQuaternionFromEuler([roll, pitch, yaw])

def create_visual_hardware(plateId):
    # 1. CAMERA STAND (L-Shape)
    # Vertical Pole (Side)
    colPole = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.01, 0.01, CAMERA_HEIGHT/2])
    visPole = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.01, 0.01, CAMERA_HEIGHT/2], rgbaColor=[0.3, 0.3, 0.3, 1])
    p.createMultiBody(0, colPole, visPole, [0, -PLATE_SIZE/2 - 0.1, CAMERA_HEIGHT/2])
    
    # Horizontal Arm (Reaching center)
    armLen = (PLATE_SIZE/2 + 0.1) / 2
    colArm = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.01, armLen, 0.01])
    visArm = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.01, armLen, 0.01], rgbaColor=[0.3, 0.3, 0.3, 1])
    p.createMultiBody(0, colArm, visArm, [0, -(PLATE_SIZE/2 + 0.1)/2, CAMERA_HEIGHT])

    # Camera Body (At Center, Looking Down)
    colCam = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.02, 0.02, 0.03])
    visCam = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02, 0.02, 0.03], rgbaColor=[0, 0, 0, 1])
    p.createMultiBody(0, colCam, visCam, [0, 0, CAMERA_HEIGHT], p.getQuaternionFromEuler([0, 0, 0])) # Lens pointing down (-Z by default?) 
    # Actually PyBullet Box is centered. Visual is just a box.
    
    # 2. BASE (Static Box below)
    colBase = p.createCollisionShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.01])
    visBase = p.createVisualShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.01], rgbaColor=[0.2, 0.2, 0.2, 1])
    p.createMultiBody(0, colBase, visBase, [0, 0, 0.5 - 0.15]) # Below plate

    # 3. SERVOS (Visual Boxes)
    colServo = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.02, 0.01, 0.025])
    visServo = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.02, 0.01, 0.025], rgbaColor=[0.1, 0.1, 0.8, 1])
    
    # Servo X (Side)
    p.createMultiBody(0, colServo, visServo, [SERVO_OFFSET_X, 0, 0.5 - 0.1])
    # Servo Y (Side)
    p.createMultiBody(0, colServo, visServo, [0, SERVO_OFFSET_Y, 0.5 - 0.1])
    # 4. CENTRAL JOINT (Universal Joint Pillar)
    # The pillar connecting Base len Plate
    pillarHeight = 0.5 - 0.15 # From Base Z to Plate Z
    colPillar = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.015, height=pillarHeight)
    visPillar = p.createVisualShape(p.GEOM_CYLINDER, radius=0.015, length=pillarHeight, rgbaColor=[0.4, 0.4, 0.4, 1])
    p.createMultiBody(0, colPillar, visPillar, [0, 0, 0.5 - pillarHeight/2])
    
    # Joint Sphere (The actual U-Joint)
    visJoint = p.createVisualShape(p.GEOM_SPHERE, radius=0.02, rgbaColor=[0.9, 0.9, 0, 1])
    p.createMultiBody(0, -1, visJoint, [0, 0, 0.5])

# Global Dictionary to store text IDs for Anti-Flicker
text_ids = {}

def draw_hud(mode, ball_x, ball_y, target_x, target_y, roll_cmd, pitch_cmd):
    if not p.isConnected(): return
    
    global text_ids
    
    # 1. MODE Text (Top Left)
    header = f"MODE: {mode} (2x SPEED)"
    uid = text_ids.get("header", -1)
    text_ids["header"] = p.addUserDebugText(header, [-0.1, 0.0, 1.0], textColorRGB=[1, 1, 1], textSize=1.5, lifeTime=0, replaceItemUniqueId=uid)

    # 2. STATUS Text (Near Ball)
    status_text = f"TARGET: ({target_x:.3f}, {target_y:.3f})\n" \
                  f"BALL:   ({ball_x:.3f}, {ball_y:.3f})\n" \
                  f"SERVO:  R{math.degrees(roll_cmd):.1f} | P{math.degrees(pitch_cmd):.1f}"
    
    uid_st = text_ids.get("status", -1)
    text_ids["status"] = p.addUserDebugText(status_text, [-0.2, 0.2, 0.7], textColorRGB=[1, 1, 0], textSize=1.2, lifeTime=0, replaceItemUniqueId=uid_st)

def draw_task_flow(t):
    if not p.isConnected(): return
    global text_ids
    
    # Simulate "Active" Task highlighting based on time
    # 100Hz Loop (10ms)
    # 0-3ms: Sensor
    # 3-6ms: PID
    # 6-10ms: Motor
    
    phase = (t % 0.01) * 1000 # 0 to 10 ms
    
    # Default Colors
    c_sensor = [0.5, 0.5, 0.5]
    c_pid = [0.5, 0.5, 0.5]
    c_motor = [0.5, 0.5, 0.5]
    c_vision = [0.5, 0.5, 0.5]
    
    # Highlight Logic
    if phase < 3: c_sensor = [0, 1, 0] # Green
    elif phase < 6: c_pid = [0, 1, 0]
    else: c_motor = [0, 1, 0]
    
    # Vision flashes every 33ms
    if (t * 1000) % 33 < 10: c_vision = [1, 0, 1] # Magenta
    
    # Draw Flow Chart in 3D (Right side)
    # POS: [X, Y, Z]
    
    # 1. VISUAL SENSOR (Cam)
    uid_v = text_ids.get("flow_vision", -1)
    text_ids["flow_vision"] = p.addUserDebugText("[CAM (33ms)]", [0.4, -0.2, 0.8], textColorRGB=c_vision, textSize=1.2, lifeTime=0, replaceItemUniqueId=uid_v)
    
    # Arrow
    uid_a1 = text_ids.get("arrow1", -1)
    text_ids["arrow1"] = p.addUserDebugText("   |   ", [0.4, -0.2, 0.75], textColorRGB=[1,1,1], textSize=1.0, lifeTime=0, replaceItemUniqueId=uid_a1)
    
    # 2. SENSOR (IMU)
    uid_s = text_ids.get("flow_sensor", -1)
    text_ids["flow_sensor"] = p.addUserDebugText("[IMU (10ms)]", [0.4, 0.0, 0.8], textColorRGB=c_sensor, textSize=1.2, lifeTime=0, replaceItemUniqueId=uid_s)

    # Arrow Down
    uid_a2 = text_ids.get("arrow2", -1)
    text_ids["arrow2"] = p.addUserDebugText("   v   ", [0.4, 0.0, 0.75], textColorRGB=[1,1,1], textSize=1.0, lifeTime=0, replaceItemUniqueId=uid_a2)

    # 3. CONTROLLER
    uid_c = text_ids.get("flow_pid", -1)
    text_ids["flow_pid"] = p.addUserDebugText("[PID CORE]", [0.4, -0.1, 0.7], textColorRGB=c_pid, textSize=1.4, lifeTime=0, replaceItemUniqueId=uid_c)
    
    # Arrow Down
    uid_a3 = text_ids.get("arrow3", -1)
    text_ids["arrow3"] = p.addUserDebugText("   v   ", [0.4, -0.1, 0.65], textColorRGB=[1,1,1], textSize=1.0, lifeTime=0, replaceItemUniqueId=uid_a3)

    # 4. MOTOR
    uid_m = text_ids.get("flow_motor", -1)
    text_ids["flow_motor"] = p.addUserDebugText("[SERVO OUT]", [0.4, -0.1, 0.6], textColorRGB=c_motor, textSize=1.2, lifeTime=0, replaceItemUniqueId=uid_m)


def draw_linkages(plateId):
    if not p.isConnected(): return

    try:
        pos, orn = p.getBasePositionAndOrientation(plateId)
        rot_mat = p.getMatrixFromQuaternion(orn)
        rot_mat = np.array(rot_mat).reshape(3,3)
        
        p_x_local = np.array([SERVO_OFFSET_X, 0, 0])
        p_y_local = np.array([0, SERVO_OFFSET_Y, 0])
        
        p_x_world = pos + rot_mat.dot(p_x_local)
        p_y_world = pos + rot_mat.dot(p_y_local)
        
        s_x_pos = np.array([SERVO_OFFSET_X, 0, 0.5 - 0.08])
        s_y_pos = np.array([0, SERVO_OFFSET_Y, 0.5 - 0.08])
        
        # Draw Lines (Red/Green)
        p.addUserDebugLine(s_x_pos, p_x_world, [1, 0, 0], 2, 0.04) # Lifetime match refresh rate
        p.addUserDebugLine(s_y_pos, p_y_world, [0, 1, 0], 2, 0.04)
    except:
        pass


def main():
    # --- 1. SETUP SIMULATION ENVIRONMENT ---
    physicsClient = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    
    # Set Time Step to match Firmware (100Hz)
    p.setTimeStep(DT_SEC)

    # Load Ground
    planeId = p.loadURDF("plane.urdf")

    # Create Plate (Visual + High Friction)
    colBoxId = p.createCollisionShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.005])
    visualShapeId = p.createVisualShape(p.GEOM_BOX, halfExtents=[PLATE_SIZE/2, PLATE_SIZE/2, 0.005], rgbaColor=[0.2, 0.6, 1, 1])
    
    plateId = p.createMultiBody(baseMass=0, # Static (Kinematic)
                                baseCollisionShapeIndex=colBoxId,
                                baseVisualShapeIndex=visualShapeId,
                                basePosition=[0, 0, 0.5])
                                
    # Set Friction for Plate
    p.changeDynamics(plateId, -1, lateralFriction=0.8, rollingFriction=0.01)

    # Create Ball
    colSphereId = p.createCollisionShape(p.GEOM_SPHERE, radius=BALL_RADIUS)
    visualSphereId = p.createVisualShape(p.GEOM_SPHERE, radius=BALL_RADIUS, rgbaColor=[1, 0, 0, 1])
    
    ballId = p.createMultiBody(baseMass=BALL_MASS,
                               baseCollisionShapeIndex=colSphereId,
                               baseVisualShapeIndex=visualSphereId,
                               basePosition=[0.0, 0.0, 0.6]) # [FIX] Start at CENTER (Flat)
                               
    # [FIX] REMOVED DAMPING completely for "Realistic Rolling"
    p.changeDynamics(ballId, -1, lateralFriction=0.1, rollingFriction=0.0001, restitution=0.9, linearDamping=0.0, angularDamping=0.0)
    # [FIX] Disable Sleeping ensuring ball always responds to physics
    p.changeDynamics(ballId, -1, activationState=p.ACTIVATION_STATE_DISABLE_SLEEPING)

    # --- SETUP VISUALS ---
    create_visual_hardware(plateId)

    # --- 2. INIT PID CONTROLLERS ---
    # Increased Gains for Faster Tracking (Kp=2.0)
    pidPosX = PID_Config(kp=2.5, ki=0.01, kd=1.8, out_min=-MAX_PLATE_ANGLE_RAD, out_max=MAX_PLATE_ANGLE_RAD)
    pidPosY = PID_Config(kp=2.5, ki=0.01, kd=1.8, out_min=-MAX_PLATE_ANGLE_RAD, out_max=MAX_PLATE_ANGLE_RAD)

    # [VISUAL FIX] Perspective View for Readability
    p.resetDebugVisualizerCamera(cameraDistance=1.0, cameraYaw=30, cameraPitch=-35, cameraTargetPosition=[0,0,0.5])

    print("--- SIMULATION STARTED ---")
    MODE_NAME = "SUPER FAST"
    print(f"MODE: {MODE_NAME}")
    print("Press Ctrl+C to stop.")

    # --- 3. MAIN LOOP ---
    try:
        frameCount = 0
        t = 0.0
        
        while p.isConnected():
            start_time = time.time()
            frameCount += 1
            t += DT_SEC

            # [DEMO FEATURE] Moving Target (Circle)
            # SUPER Fast: Period 1.5 seconds
            radius = 0.07 * min(t / 2.0, 1.0)
            target_x = radius * math.cos(t * 2 * math.pi / 1.5)
            target_y = radius * math.sin(t * 2 * math.pi / 1.5)

            # A. SENSOR READ
            try:
                ballPos, ballOrn = p.getBasePositionAndOrientation(ballId)
            except:
                break # Exit if disconnected
                
            ball_x_meas = ballPos[0]
            ball_y_meas = ballPos[1]
            ball_z_meas = ballPos[2]
            
            # Check for Fall
            if ball_z_meas < 0.1:
                print("!!! BALL FELL OFF !!! Resetting...")
                p.resetBasePositionAndOrientation(ballId, [0,0,0.6], [0,0,0,1])
                p.resetBaseVelocity(ballId, [0,0,0], [0,0,0])
                t = 0 # Reset timer

            # B. PID COMPUTE
            roll_cmd = pidPosX.compute(target_x, ball_x_meas)
            
            # [FIX DIRECTION] Invert Y Axis (Pitch) to prevent runaway
            pitch_cmd = -pidPosY.compute(target_y, ball_y_meas)
            
            # C. ACTUATE
            new_orn = get_quaternion_from_euler(pitch_cmd, roll_cmd, 0)
            p.resetBasePositionAndOrientation(plateId, [0, 0, 0.5], new_orn)
            
            # [VISUAL] Update HUD (Every frame logic, PyBullet handles update via ID)
            # Use replaceItemUniqueId to avoid flicker
            draw_hud(MODE_NAME, ball_x_meas, ball_y_meas, target_x, target_y, roll_cmd, pitch_cmd)
            draw_task_flow(t)
            draw_linkages(plateId)  
            
            # E. STEP
            try:
                p.stepSimulation()
            except:
                break
            
            # DEBUG LOGGING (Every 10 frames)
            if frameCount % 10 == 0:
                print(f"Ball: ({ball_x_meas:.3f}, {ball_y_meas:.3f}) | Tgt: ({target_x:.3f}, {target_y:.3f}) | Cmd: R{math.degrees(roll_cmd):.1f} P{math.degrees(pitch_cmd):.1f}")
            
            # Sync with Real Time
            elapsed = time.time() - start_time
            if elapsed < DT_SEC:
                time.sleep(DT_SEC - elapsed)

                
    except KeyboardInterrupt:
        p.disconnect()

if __name__ == "__main__":
    main()
