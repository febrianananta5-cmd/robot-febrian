
class PIDController:
    def __init__(
        self,
        kp,
        ki,
        kd,
        setpoint=0.0,
        integral_limit=100.0
    ):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.integral_limit = integral_limit

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, measurement, dt):
        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        error = self.setpoint - measurement

        self.integral += error * dt

        # Anti-windup protection
        self.integral = max(
            -self.integral_limit,
            min(self.integral, self.integral_limit)
        )

        derivative = (
            error - self.previous_error
        ) / dt

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        self.previous_error = error

        return output
