# pid_controller.py
from system_config import DT_SEC

class PID_Config:
    def __init__(self, kp=0.0, ki=0.0, kd=0.0, out_min=0.0, out_max=0.0):
        # Coefficients
        self.Kp = kp
        self.Ki = ki
        self.Kd = kd
        
        # Limits
        self.outMin = out_min
        self.outMax = out_max
        
        # State
        self.integral = 0.0
        self.prevError = 0.0
        self.prevOutput = 0.0
        
        # Reference Logic / Advanced Features
        self.isInverted = False
        self.maxChangePerSec = 0.0 # 0 means disabled

    def reset(self):
        self.integral = 0.0
        self.prevError = 0.0
        self.prevOutput = 0.0

    def compute(self, setpoint, measured):
        # 1. Calculate Error
        if self.isInverted:
            error = measured - setpoint
        else:
            error = setpoint - measured
            
        # 2. Integral (with Anti-windup buffering)
        self.integral += error * DT_SEC
        
        # Clamp Integral to Output Limits (Simple Anti-windup)
        if self.integral > self.outMax:
            self.integral = self.outMax
        elif self.integral < self.outMin:
            self.integral = self.outMin
            
        # 3. Compute Terms
        P = self.Kp * error
        I = self.Ki * self.integral
        D = self.Kd * (error - self.prevError) / DT_SEC
        
        output = P + I + D
        
        self.prevError = error
        
        # 4. Slew Rate Limiting (Combats Jitter & Violent Moves)
        if self.maxChangePerSec > 0.0:
            max_change = self.maxChangePerSec * DT_SEC
            change = output - self.prevOutput
            
            if change > max_change:
                change = max_change
            elif change < -max_change:
                change = -max_change
                
            output = self.prevOutput + change
            
        # 5. Final Output Clamping
        if output > self.outMax:
            output = self.outMax
        elif output < self.outMin:
            output = self.outMin
            
        self.prevOutput = output
        
        return output
