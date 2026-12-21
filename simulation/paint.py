"""Makes the world look like a photo from above: textures, muddy water, sunlight and shadows."""

import numpy as np

from config import CELL, WORLD_SIZE

SUN = np.array([-0.45, -0.55, -0.70])  # direction to the sun: in the south-west, fairly high (z = down)
SHADOW_CELL = 0.2  # m, shadows are worked out on a coarser grid, which is much faster
HIGHEST = 12.0  # m, nothing in the world is higher
MUD = (122, 108, 78)
SKY = (176, 190, 198)


def stretch(coarse, spacing):
    """Blow a coarse grid up to the size of the world, with smooth steps in between.

    Args:
        coarse: Grid of values.
        spacing: Distance between two of its values, in m.

    Returns:
        A grid with one value per cell of the world.
    """
    position = np.arange(round(WORLD_SIZE / CELL), dtype=np.float32) * CELL / spacing
    before = np.minimum(position.astype(int), len(coarse) - 2)
    part = np.clip(position - before, 0, 1)
    part = part * part * (3 - 2 * part)
    rows = coarse[before] * (1 - part)[:, None] + coarse[before + 1] * part[:, None]
    return rows[:, before] * (1 - part) + rows[:, before + 1] * part


def noise(rng, size):
    """Random smooth blobs, around 0 and mostly between -1 and 1. Size is how big the blobs are, in m."""
    count = int(WORLD_SIZE / size) + 2
    return stretch(rng.standard_normal((count, count), dtype=np.float32), size)


def paint_grass(rng):
    """Grass with lush, dry and worn places. Returns the color of every cell."""
    green = np.array([92, 110, 58], dtype=np.float32)
    dry = np.array([138, 130, 84], dtype=np.float32)
    dryness = np.clip(0.3 + 0.16 * noise(rng, 14) + 0.12 * noise(rng, 3) + 0.10 * noise(rng, 0.5), 0, 1)
    return green + dryness[..., None] * (dry - green)


def paint_water(rng, color, ground, water):
    """Cover the flooded cells with muddy water. In shallow water the ground shines through. Changes color."""
    hidden = 1 - 0.6 * np.exp(np.minimum(ground, 0) / 0.2)  # 0 = clear, 1 = you can't see the ground
    mud = np.array(MUD, dtype=np.float32) * (1 + 0.06 * noise(rng, 12) + 0.08 * np.clip(ground, -3, 0))[..., None]
    color[water] += (hidden[..., None] * (mud - color))[water]

    ripples = np.clip(1 - np.abs(noise(rng, 0.45) + 0.6 * noise(rng, 0.2)), 0, 1) ** 2  # thin, wavy lines
    windy = np.clip(0.5 + 0.35 * noise(rng, 10), 0, 1)  # calm and windy places
    reflection = 0.06 + 0.18 * ripples * windy
    color[water] += (reflection[..., None] * (np.array(SKY, dtype=np.float32) - color))[water]


def light(surface):
    """How bright the sun makes every cell. Flat ground in the sun is 1."""
    north, east = np.gradient(surface, CELL)
    facing = (-SUN[2] - SUN[0] * north - SUN[1] * east) / np.sqrt(1 + east**2 + north**2)
    return 0.5 + 0.5 * sunlit(surface) * np.clip(facing / -SUN[2], 0, 1.5)


def sunlit(surface):
    """1 where the sun reaches a cell, 0 where something higher is in the way."""
    step = round(SHADOW_CELL / CELL)
    heights = surface[::step, ::step]
    size = len(heights)
    flat = np.hypot(SUN[0], SUN[1])
    rows, columns = np.mgrid[0:size, 0:size]
    lit = np.ones_like(heights)
    for distance in np.arange(SHADOW_CELL, HIGHEST * flat / -SUN[2], SHADOW_CELL):  # walk towards the sun
        row = np.clip(rows + round(distance * SUN[0] / flat / SHADOW_CELL), 0, size - 1)
        column = np.clip(columns + round(distance * SUN[1] / flat / SHADOW_CELL), 0, size - 1)
        lit[heights[row, column] > heights + distance * -SUN[2] / flat + 0.1] = 0
    for axis in (0, 1):  # average with the neighbours, for a soft edge
        lit = (np.roll(lit, 1, axis) + 2 * lit + np.roll(lit, -1, axis)) / 4
    return stretch(lit, SHADOW_CELL)
