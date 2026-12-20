class HeightPID:
    """Decides how hard the motors push, to reach and hold a target height."""

    def __init__(self, kp, ki, kd, hover_thrust, max_thrust):
        self.kp = kp                            # How strongly to react to the distance from the target
        self.ki = ki                            # How strongly to react to error that has added up over time
        self.kd = kd                            # How strongly to brake
        self.hover_thrust = hover_thrust        # Push that cancels gravity - 1 kg × 9.81 = 9.81 N
        self.max_thrust = max_thrust            # The most the motors can give - 19.62 N
        self.integral = 0.0                     # The added error so far


    def update(self,target, z, v, dt):
        """
            Runs x times per second and returns the thrust needed to reach the target:
                target - the height we want to reach
                z - the height at the moment
                v - the current vertical speed (velocity)
                dt - time since the last step (update)
        """
        error = target - z
        new_integral = self.integral + error * dt

        wanted = self.hover_thrust + self.kp * error + self.ki * new_integral - self.kd * v
        thrust = min(max(wanted, 0.0), self.max_thrust)

        # Anti-windup: only remember the error while the motors are not at their limit.
        if thrust == wanted:
            self.integral = new_integral
        return thrust