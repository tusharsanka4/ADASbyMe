# 1. class FIRST
class PID:
    def __init__(self, kp, ki, kd, dt=0.05):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt
        self.prev_error = 0
        self.integral = 0

    def compute(self, target, current):
        error = target - current
        self.integral += error * self.dt
        derivative = (error - self.prev_error) / self.dt
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * derivative


# 2. test code AFTER
pid = PID(kp=1.0, ki=0.1, kd=0.05)
speed = 0
for _ in range(100):
    throttle = pid.compute(target=60, current=speed)
    speed += throttle * 0.05
    print(f"speed: {speed:.2f}, throttle: {throttle:.2f}")



