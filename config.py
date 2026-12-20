import math

# The world
GRAVITY = 9.81  # m/s²
DT = 0.01  # s, length of one simulation step

# The drone, as the controller knows it
DRONE_MASS = 1.0  # kg, the real mass can differ (see experiments/hover.py)
HOVER_THRUST = DRONE_MASS * GRAVITY  # N, cancels gravity
MAX_THRUST = 2 * HOVER_THRUST  # N, the motors' limit

# Thrust controller gains: height in, thrust out
THRUST_KP = 4.0
THRUST_KI = 1.0
THRUST_KD = 3.0

# The drone seen from behind
ARM = 0.2  # m, from the centre to each motor
INERTIA = 0.01  # kg·m², how hard the drone is to turn
MAX_ROLL = math.radians(30)  # rad
MAX_TORQUE = MAX_THRUST / 2 * ARM  # N·m, one motor at full power, the other off

# Position controller gains: distance in, roll angle out
POSITION_KP = 0.1
POSITION_KD = 0.18

# Roll controller gains: angle in, torque out
ROLL_KP = 1.0
ROLL_KD = 0.2
