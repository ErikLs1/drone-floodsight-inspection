"""The PID controller, used for every value the drone has to hold."""


class PID:

    def __init__(self, kp, ki, kd, low, high):
        """Set up the controller.

        Args:
            kp: How strongly to react to the error now.
            ki: How strongly to react to error that has added up over time. 0 turns this part off.
            kd: How strongly to brake.
            low: The smallest command allowed.
            high: The largest command allowed.
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.low = low
        self.high = high
        self.integral = 0.0  # the added-up error so far

    def update(self, error, rate, dt):
        """Calculate the next command.

        Args:
            error: Target minus current value, for example metres or radians.
            rate: How fast the current value is changing, for example the speed if the value is a height.
            dt: Time since the last step, in seconds.

        Returns:
            The command, always between low and high.
        """
        new_integral = self.integral + error * dt

        wanted = self.kp * error + self.ki * new_integral - self.kd * rate
        command = min(max(wanted, self.low), self.high)

        if command == wanted:
            self.integral = new_integral
        return command
