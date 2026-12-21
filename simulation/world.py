"""The flooded neighbourhood the drone flies over: made up, but always the same for the same seed.

The world is a grid of small square cells, seen from above. grid[row, column] is the cell at
x = row * CELL (north) and y = column * CELL (east), so row 0 is the south edge.
The maps hold heights, positive = up: something at height h is at z = -h.
"""

import math
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from config import CELL, WORLD_SIZE
from simulation.paint import light, noise, paint_grass, paint_water

TREES = 70
CARS = 12
TRIES = 1000  # random spots to try for trees and cars, so that a full world doesn't search forever
DEEPEST = -1.6  # m, houses and trees stand on ground higher than this: not in the river itself

ROOFS = ((148, 84, 64), (124, 74, 58), (92, 90, 92), (112, 104, 98), (160, 104, 78))
CAR_COLORS = ((222, 222, 220), (40, 42, 46), (150, 154, 158), (140, 36, 34), (44, 70, 112))
ASPHALT = (112, 111, 110)
SIDEWALK = (158, 154, 146)
GRAVEL = (150, 140, 122)


class Kind(IntEnum):
    """What a cell shows from above."""

    GRASS = 0
    WATER = 1
    ROAD = 2
    FLOODED_ROAD = 3
    HOUSE = 4
    FLOODED_HOUSE = 5
    TREE = 6
    CAR = 7


@dataclass
class House:
    """One house. Flooded means there is water at its walls."""

    x: float  # m, centre, north
    y: float  # m, centre, east
    width: float  # m, along the street
    depth: float  # m, away from the street
    angle: float  # rad, direction of the street, 0 = north, positive = towards east
    flooded: bool


@dataclass
class World:
    """Everything there is to know about the neighbourhood. The water level is at height 0."""

    ground: np.ndarray  # m, height of the bare earth, below 0 = under water
    surface: np.ndarray  # m, height of what you see from above: roofs, trees, water, grass
    kind: np.ndarray  # which Kind each cell is
    color: np.ndarray  # red, green, blue from 0 to 255
    houses: list[House]


@dataclass
class Road:
    """A road with gentle bends from one edge of the world to the other."""

    position: float  # m, where it crosses the world
    bend: float  # rad, where its bends are
    north: bool  # True if it goes north, False if it goes east

    def middle(self, along):
        """How far to the side the middle of the road is, after following it for a distance (m)."""
        return self.position + 2.5 * np.sin(along / 17 + self.bend)

    def point(self, along):
        """The x, y and direction (rad, 0 = north) of the road after following it for a distance (m)."""
        side = self.middle(along)
        turn = math.atan(2.5 / 17 * math.cos(along / 17 + self.bend))
        return (along, side, turn) if self.north else (side, along, math.pi / 2 - turn)


def build_world(seed):
    """Make a neighbourhood with a river that has flooded it.

    Args:
        seed: The same seed gives the same world.

    Returns:
        The World.
    """
    rng = np.random.default_rng(seed)
    ground = make_ground(rng)
    world = World(ground, ground.copy(), np.full(ground.shape, Kind.GRASS, dtype=np.uint8), paint_grass(rng), [])
    roads = [Road(position, rng.uniform(0, 6), north=True) for position in (24, 73)]
    roads += [Road(position, rng.uniform(0, 6), north=False) for position in (38, 76)]

    add_roads(world, roads)
    add_houses(world, roads, rng)
    add_cars(world, roads, rng)
    add_trees(world, rng)
    add_water(world, rng)

    roughness = np.where(np.isin(world.kind, (Kind.WATER, Kind.FLOODED_ROAD)), 0.01, 0.04)
    brightness = light(world.surface) * (1 + roughness * rng.standard_normal(ground.shape, dtype=np.float32))
    world.color = np.clip(world.color * brightness[..., None], 0, 255).astype(np.uint8)
    return world


def make_ground(rng):
    """The height of the bare earth: low at the river in the south, rising to the north, with gentle hills."""
    along = np.arange(round(WORLD_SIZE / CELL), dtype=np.float32) * CELL
    y, x = np.meshgrid(along, along)
    river = 12 + 5 * np.sin(y / 18 + rng.uniform(0, 6))  # the middle of the river
    distance = np.abs(x - river)
    ground = np.where(distance < 6, -3 + distance / 4, -1.5 + (distance - 6) * 0.05)
    return ground + 0.3 * noise(rng, 15) + 0.1 * noise(rng, 5) + 0.02 * noise(rng, 1)


def cells_around(x, y, reach, angle):
    """The cells around a point, and where they are as seen from it.

    Args:
        x, y: The point, in m.
        reach: How far to look in each direction, in m.
        angle: Which way "along" points, in rad, 0 = north, positive = towards east.

    Returns:
        The index of the cells, and for each cell how far it is along that direction and to the left of it, in m.
    """
    rows = slice(max(0, round((x - reach) / CELL)), round((x + reach) / CELL))
    columns = slice(max(0, round((y - reach) / CELL)), round((y + reach) / CELL))
    numbers = np.arange(round(WORLD_SIZE / CELL))
    east, north = np.meshgrid(numbers[columns] * CELL - y, numbers[rows] * CELL - x)
    along = north * math.cos(angle) + east * math.sin(angle)
    left = north * math.sin(angle) - east * math.cos(angle)
    return (rows, columns), along, left


def add_roads(world, roads):
    """Draw the roads with a sidewalk on both sides and a dashed line in the middle."""
    along = np.arange(round(WORLD_SIZE / CELL), dtype=np.float32) * CELL
    y, x = np.meshgrid(along, along)
    from_middle = [np.abs(y - road.middle(x)) if road.north else np.abs(x - road.middle(y)) for road in roads]

    nearest = np.min(from_middle, axis=0)
    world.kind[nearest < 3.8] = Kind.ROAD
    world.color[nearest < 3.8] = SIDEWALK
    world.color[nearest < 2.7] = ASPHALT
    for road, distance in zip(roads, from_middle, strict=True):
        crossing = np.sort(from_middle, axis=0)[1] < 5
        dashes = (x if road.north else y) % 4 < 2
        world.color[(distance < 0.08) & dashes & ~crossing] = (205, 203, 196)


def add_houses(world, roads, rng):
    """Put houses along both sides of the roads, each with a driveway."""
    for road in roads:
        for side in (-1, 1):
            for along in np.arange(9, WORLD_SIZE - 8, 13.5):
                x, y, angle = road.point(along + rng.uniform(-1.5, 1.5))
                width, depth = rng.uniform(8, 12), rng.uniform(7, 9)
                away = side * rng.uniform(10, 12)
                x, y = x + away * math.sin(angle), y - away * math.cos(angle)
                add_house(world, rng, x, y, width, depth, angle, away)


def add_house(world, rng, x, y, width, depth, angle, away):
    """Build one house, if there is room for it. Away is how far to the left of the road it is, in m."""
    cells, along, left = cells_around(x, y, 14, angle)
    ground, kind = world.ground[cells], world.kind[cells]
    from_end, from_side = width / 2 - np.abs(along), depth / 2 - np.abs(left)  # m, how far inside the walls
    inside = np.minimum(from_end, from_side)
    garden = inside > -1.5
    off_the_map = min(x, y) < 7 or max(x, y) > WORLD_SIZE - 7
    if off_the_map or ground[garden].min() < DEEPEST or (kind[garden] != Kind.GRASS).any():
        return

    to_road = -left * np.sign(away)
    driveway = (np.abs(along - width / 4) < 1.4) & (to_road > 0) & (to_road < abs(away)) & (kind == Kind.GRASS)
    kind[driveway] = Kind.ROAD
    world.color[cells][driveway] = GRAVEL

    house = inside > 0
    flooded = bool(ground[inside > -2 * CELL].min() < 0)
    four_slopes = rng.random() < 0.5  # the roof slopes down on all four sides, or only on two
    roof = 0.7 * (inside if four_slopes else from_side)
    chimney = (np.abs(along - width / 5) < 0.4) & (np.abs(left - 0.8) < 0.4)
    height = ground[house].max() + rng.uniform(2.8, 4) + roof + chimney
    tiles = 1 + 0.08 * np.sin(2 * np.pi * left / 0.35)
    world.surface[cells][house] = height[house]
    world.color[cells][house] = (np.array(ROOFS[rng.integers(len(ROOFS))]) * tiles[..., None])[house]
    kind[house] = Kind.FLOODED_HOUSE if flooded else Kind.HOUSE
    world.houses.append(House(x, y, width, depth, angle, flooded))


def add_cars(world, roads, rng):
    """Put cars on the roads, where the water isn't deep."""
    cars = 0
    for _ in range(TRIES):
        if cars == CARS:
            break
        x, y, angle = roads[rng.integers(len(roads))].point(rng.uniform(4, WORLD_SIZE - 4))
        x, y = x - 1.6 * math.sin(angle), y + 1.6 * math.cos(angle)  # drive on the right
        cells, along, left = cells_around(x, y, 3, angle)
        car = (np.abs(along) / 2.15) ** 6 + (np.abs(left) / 0.9) ** 6 < 1  # a rectangle with round corners
        if world.ground[cells][car].min() < -0.4 or (world.kind[cells][car] != Kind.ROAD).any():
            continue
        cabin = (along > -1.6) & (along < 0.9)
        glass = cabin & ((along > 0.4) | (along < -1.2))
        color = np.where(glass[..., None], (36, 42, 50), CAR_COLORS[rng.integers(len(CAR_COLORS))])
        world.surface[cells][car] = (world.ground[cells] + np.where(cabin, 1.45, 0.95))[car]
        world.color[cells][car] = color[car]
        world.kind[cells][car] = Kind.CAR
        cars += 1


def add_trees(world, rng):
    """Plant trees on free land. They may grow into each other."""
    leaves = noise(rng, 0.45) + 0.5 * noise(rng, 0.15)
    trees = 0
    for _ in range(TRIES):
        if trees == TREES:
            break
        y, x = rng.uniform(3, WORLD_SIZE - 3, 2)
        radius = rng.uniform(1.2, 3.2)
        cells, along, left = cells_around(x, y, 1.4 * radius, rng.uniform(0, 6))
        direction = np.arctan2(left, along)
        edge = radius * (1 + 0.12 * np.sin(3 * direction) + 0.08 * np.sin(7 * direction))
        from_middle = np.hypot(along, left) / edge + 0.08 * leaves[cells]  # 0 in the middle, 1 at the edge
        tree = from_middle < 1
        if (
            world.ground[cells][tree].min() < DEEPEST
            or not np.isin(world.kind[cells][tree], (Kind.GRASS, Kind.TREE)).all()
        ):
            continue
        crown = 2.2 * radius + 1 - 0.8 * radius * from_middle**2 + 0.35 * leaves[cells]
        height = world.ground[cells] + crown
        higher = tree & (height > world.surface[cells])
        green = np.array([rng.uniform(56, 84), rng.uniform(80, 98), rng.uniform(38, 48)])
        world.surface[cells][higher] = height[higher]
        world.color[cells][higher] = (green * (1 + 0.12 * leaves[cells])[..., None])[higher]
        world.kind[cells][higher] = Kind.TREE
        trees += 1


def add_water(world, rng):
    """Flood all the grass and roads that lie below the water level."""
    below = world.ground < 0
    grass, road = below & (world.kind == Kind.GRASS), below & (world.kind == Kind.ROAD)
    world.kind[grass] = Kind.WATER
    world.kind[road] = Kind.FLOODED_ROAD
    world.surface[grass | road] = 0
    paint_water(rng, world.color, world.ground, grass | road)
