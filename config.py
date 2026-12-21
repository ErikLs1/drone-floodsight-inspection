import math

# The world
WORLD_SIZE = 150.0  # m, length of each side
CELL = 0.05  # m, size of the small squares the world is made of

# The camera
PHOTO_WIDTH = 480  # pixels
PHOTO_HEIGHT = 360  # pixels
FIELD_OF_VIEW = math.radians(70)  # how wide it sees, from the left edge of the photo to the right edge

# The mission
PHOTO_OVERLAP = 0.3  # how much of a photo also shows on the next one
CRUISE_SPEED = 5.0  # m/s, how fast the target moves ahead of the drone
MAP_CELL = 0.2  # m, size of the squares of the photo map
