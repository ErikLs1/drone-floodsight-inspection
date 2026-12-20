# The world
GRAVITY = 9.81  # m/s²
DT = 0.01  # s, length of one simulation step

# The drone, as the controller knows it
DRONE_MASS = 1.0  # kg
HOVER_THRUST = DRONE_MASS * GRAVITY  # N, cancels gravity
MAX_THRUST = 2 * HOVER_THRUST  # N, the motors' limit

# Height controller gains
HEIGHT_KP = 4.0
HEIGHT_KI = 1.0
HEIGHT_KD = 3.0
