import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import re

# ==========================================
# CONFIGURATION
# ==========================================
SERIAL_PORT = 'COM6' # Thay đổi thành cổng COM của mạch STM32
BAUD_RATE = 115200

# ==========================================
# SETUP PLOT
# ==========================================
fig, ax = plt.subplots()
x_data, y_data = [], []
scat = ax.scatter([], [], c='red', s=50) # Quả bóng
trail, = ax.plot([], [], 'b-', alpha=0.5) # Vết bóng

def init():
    ax.set_xlim(0, 320)
    ax.set_ylim(240, 0) # Lật ngược Y cho giống ảnh Camera
    ax.set_aspect('equal')
    ax.grid(True)
    ax.set_title("Ball Trajectory (Real-time)")
    return scat, trail

def update(frame):
    global x_data, y_data
    
    # Đọc dữ liệu từ Serial
    while ser.in_waiting:
        try:
            line = ser.readline().decode('utf-8').strip()
            # Format mong đợi: Min:0,Max:320,BallX:150.0,BallY:120.0
            if "BallX" in line:
                # Dùng Regex để tách số
                match_x = re.search(r'BallX:([\d\.]+)', line)
                match_y = re.search(r'BallY:([\d\.]+)', line)
                
                if match_x and match_y:
                    bx = float(match_x.group(1))
                    by = float(match_y.group(1))
                    
                    x_data.append(bx)
                    y_data.append(by)
                    
                    # Giữ lại 50 điểm gần nhất làm "đuôi"
                    if len(x_data) > 50:
                        x_data.pop(0)
                        y_data.pop(0)
                        
                    scat.set_offsets([[bx, by]])
                    trail.set_data(x_data, y_data)
        except:
            pass
            
    return scat, trail

# ==========================================
# MAIN
# ==========================================
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    print(f"Connected to {SERIAL_PORT}")
    
    ani = FuncAnimation(fig, update, init_func=init, interval=50, blit=True)
    plt.show()
    
    ser.close()
except Exception as e:
    print(f"Error: {e}")
    print("Mẹo: Hãy kiểm tra đúng cổng COM trong Device Manager.")
