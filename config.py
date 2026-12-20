import math

# The world
GRAVITY = 9.81  # m/s²
DT = 0.01  # s, length of one simulation step

# The drone, as the controller knows it
DRONE_MASS = 1.0  # kg, the real mass can differ
HOVER_THRUST = DRONE_MASS * GRAVITY  # N, cancels gravity
MAX_THRUST = 2 * HOVER_THRUST  # N, the motors' limit

# Thrust controller gains: height in, thrust out
THRUST_KP = 4.0
THRUST_KI = 1.0
THRUST_KD = 3.0

# The drone's body
ARM = 0.2  # m, from the centre to each motor
MOTOR_OFFSET = ARM / math.sqrt(2)  # m, how far each motor sits to the side and to the front or back
INERTIA = 0.01  # kg·m², how hard it is to lean in any direction
INERTIA_YAW = 0.02  # kg·m², turning the nose is harder than leaning
YAW_PER_THRUST = 0.02  # N·m per N, how much a spinning propeller twists the drone

# Limits
MAX_ROLL = math.radians(30)  # rad, also for pitch
MAX_TORQUE = MAX_THRUST / 2 * MOTOR_OFFSET  # N·m, two motors on one side at full power, the others off
MAX_YAW_TORQUE = MAX_THRUST / 2 * YAW_PER_THRUST  # N·m, one diagonal pair at full power, the other off

# Position controller gains: distance in, roll or pitch angle out
POSITION_KP = 0.1
POSITION_KD = 0.18

# Roll and pitch controller gains: angle in, torque out
ROLL_KP = 1.0
ROLL_KD = 0.2

# Yaw controller gains: angle in, torque out
YAW_KP = 0.2
YAW_KD = 0.12

# Sensors: readings per second and typical error
GPS_RATE = 5  # per second
GPS_POSITION_NOISE = (0.5, 0.5, 1.0)  # m, height is the weak side of GPS
GPS_VELOCITY_NOISE = 0.1  # m/s
BAROMETER_RATE = 50  # per second
BAROMETER_NOISE = 0.3  # m
MAGNETOMETER_RATE = 10  # per second
MAGNETOMETER_NOISE = 0.05  # rad
GYRO_NOISE = 0.01  # rad/s
GYRO_BIAS = 0.02  # rad/s, about 1 degree per second
ACCELEROMETER_NOISE = 0.2  # m/s²

# Estimator: how strongly each sensor pulls the estimate back
TILT_GAIN = 0.0005  # per accelerometer reading, gentle because the accelerometer is fooled when the drone speeds up
YAW_GAIN = 0.05  # per magnetometer reading
ACCELERATION_UNCERTAINTY = 1.0  # m/s², how wrong the calculated acceleration can be

# The world
WORLD_SIZE = 150.0  # m, length of each side
CELL = 0.05  # m, size of the small squares the world is made of

# The camera
PHOTO_WIDTH = 480  # pixels
PHOTO_HEIGHT = 360  # pixels
FIELD_OF_VIEW = math.radians(70)  # how wide it sees, from the left edge of the photo to the right edge

