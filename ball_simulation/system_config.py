# system_config.py

# --- REAL WORLD CONSTANTS (Matched with Firmware) ---

# Time Step (Must match STM32 Loop Time for PID behavior consistency)
DT_SEC = 0.01   # 100Hz

# Physical Dimensions (m)
PLATE_SIZE = 0.30       # 30cm
BALL_RADIUS = 0.02      # 2cm
BALL_MASS = 0.05        # 50g

# Servo / Mechanical Limits
MAX_SERVO_ANGLE = 45.0  # Degrees (+/- from center)
MAX_PLATE_ANGLE_RAD = 12.0 * (3.14159 / 180.0) # +/- 12 degrees converted to radians

# Target (Center of the plate)
TARGET_X = 0.0
TARGET_Y = 0.0
