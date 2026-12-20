import numpy as np
import pytest

from config import CELL, WORLD_SIZE
from simulation.paint import sunlit
from simulation.world import CARS, TREES, Kind, build_world, cells_around


@pytest.fixture(scope="module")
def world():
    return build_world(seed=7)


def test_the_same_seed_gives_the_same_world(world):
    again = build_world(seed=7)
    assert (again.color == world.color).all()
    assert again.houses == world.houses
    assert build_world(seed=8).houses != world.houses


def test_every_map_covers_the_whole_world(world):
    cells = round(WORLD_SIZE / CELL)
    for grid in (world.ground, world.surface, world.kind):
        assert grid.shape == (cells, cells)
    assert world.color.shape == (cells, cells, 3)


def test_water_is_exactly_where_the_bare_ground_is_below_zero(world):
    water = np.isin(world.kind, (Kind.WATER, Kind.FLOODED_ROAD))
    assert (world.ground[water] < 0).all()
    assert (world.surface[water] == 0).all()
    dry = np.isin(world.kind, (Kind.GRASS, Kind.ROAD))
    assert (world.ground[dry] >= 0).all()


def test_flooded_houses_have_water_at_their_walls(world):
    for house in world.houses:
        cells, along, left = cells_around(house.x, house.y, 14, house.angle)
        at_walls = (np.abs(along) < house.width / 2 + 2 * CELL) & (np.abs(left) < house.depth / 2 + 2 * CELL)
        assert house.flooded == (world.ground[cells][at_walls].min() < 0)


@pytest.mark.parametrize("seed", (0, 3))
def test_every_world_has_everything_in_it(seed):
    world = build_world(seed)
    assert len(world.houses) >= 10
    assert 0 < sum(house.flooded for house in world.houses) < len(world.houses)
    assert (world.kind == Kind.TREE).sum() * CELL**2 > TREES * 3  # m²
    assert (world.kind == Kind.CAR).sum() * CELL**2 == pytest.approx(CARS * 4.3 * 1.8, rel=0.1)


def test_houses_and_trees_stand_above_the_ground(world):
    assert (world.surface >= world.ground).all()
    roofs = np.isin(world.kind, (Kind.HOUSE, Kind.FLOODED_HOUSE))
    assert (world.surface[roofs] - world.ground[roofs]).min() > 2.5


def test_a_tower_throws_its_shadow_away_from_the_sun():
    surface = np.zeros((2000, 2000), dtype=np.float32)
    surface[980:1020, 980:1020] = 10  # 2 m wide, in the middle of the world
    lit = sunlit(surface)
    assert lit[1080, 1090] < 0.1  # north-east of it: shadow, because the sun is in the south-west
    assert lit[900, 900] == pytest.approx(1)
