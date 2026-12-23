import math
import random
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from compare import expansion_totals
from helpers import Map, load_map
from student_code import search, shortest_path
from test import MAP_40_ANSWERS


def all_pairs(city):
    """Floyd–Warshall reference independent of the heap and route reconstruction."""
    nodes = range(len(city.roads))
    xy = city.intersections
    cost = [[math.inf] * len(nodes) for _ in nodes]
    for i in nodes:
        cost[i][i] = 0
        for j in city.roads[i]:
            cost[i][j] = math.dist(xy[i], xy[j])
    for k in nodes:
        for i in nodes:
            for j in nodes:
                cost[i][j] = min(cost[i][j], cost[i][k] + cost[k][j])
    return cost


class RouteTests(unittest.TestCase):
    def check_routes(self, city):
        for start, row in enumerate(all_pairs(city)):
            for goal, expected in enumerate(row):
                for algorithm in ("astar", "dijkstra"):
                    with self.subTest(start=start, goal=goal, algorithm=algorithm):
                        route = search(city, start, goal, algorithm=algorithm)
                        self.assertAlmostEqual(route.cost, expected)
                        self.assertNotIn(goal, route.expanded)
                        self.assertEqual(len(set(route.expanded)), len(route.expanded))
                        if math.isinf(expected):
                            self.assertEqual(route.path, ())
                            continue
                        self.assertEqual((route.path[0], route.path[-1]), (start, goal))
                        total = 0
                        for a, b in zip(route.path, route.path[1:], strict=False):
                            self.assertIn(b, city.roads[a])
                            total += math.dist(city.intersections[a], city.intersections[b])
                        self.assertAlmostEqual(total, expected)

    def test_bundled_maps(self):
        for size, edges in ((10, 12), (40, 123)):
            city = load_map(f"map-{size}.json")
            self.assertEqual(len(city.intersections), size)
            self.assertEqual(sum(map(len, city.roads)), 2 * edges)
            self.check_routes(city)

    def test_directed_graphs(self):
        rng = random.Random(41)
        nodes = range(8)
        for _ in range(12):
            xy = {i: (rng.random(), rng.random()) for i in nodes}
            roads = [[j for j in nodes if i != j and rng.random() < 0.3] for i in nodes]
            self.check_routes(Map(xy, roads))

    def test_course_routes(self):
        city = load_map("map-40.pickle")
        for start, goal, path in MAP_40_ANSWERS:
            self.assertEqual(shortest_path(city, start, goal), path)

    def test_unreachable(self):
        city = load_map("map-10.json")
        self.assertEqual(shortest_path(city, 8, 0), [])
        self.assertEqual(search(city, 8, 0).expanded, (8, 9))

    def test_invalid_queries(self):
        city = load_map("map-10.json")
        for start, goal in ((-1, 0), (0, 10), (10, 10)):
            with self.assertRaises(KeyError):
                shortest_path(city, start, goal)
        with self.assertRaises(ValueError):
            search(city, 0, 1, algorithm="unknown")

    def test_zero_cost_cycle_and_equal_routes(self):
        city = Map({0: (0, 0), 1: (0, 0), 2: (0, 0), 3: (1, 1)}, [[2, 1], [3], [0, 3], []])
        self.assertEqual(shortest_path(city, 0, 3), [0, 2, 3])
        self.check_routes(city)

    def test_full_comparison(self):
        self.assertEqual(expansion_totals(load_map("map-40.json")), (8814, 31200))

    def test_expansion_counts(self):
        city = load_map("map-40.json")
        for algorithm, expected in (("astar", 10), ("dijkstra", 35)):
            route = search(city, 8, 24, algorithm=algorithm)
            self.assertEqual(len(route.expanded), expected)
            self.assertEqual(route.expanded[0], 8)


class MapTests(unittest.TestCase):
    def test_legacy_names_only_alias_bundled_json(self):
        self.assertEqual(load_map("map-10.pickle"), load_map("map-10.json"))
        with self.assertRaises(ValueError):
            load_map("other.pickle")

    def test_round_trip(self):
        with TemporaryDirectory() as folder:
            city = load_map("map-40.json")
            path = Path(folder) / "example.json"
            city.save(path)
            self.assertEqual(city, load_map(path))

    def test_invalid_json_structure(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "bad.json"
            path.write_text('{"intersections": [[0, 0]], "roads": [null]}')
            with self.assertRaisesRegex(ValueError, "roads"):
                load_map(path)

    def test_invalid_maps(self):
        for points, roads in [({0: (math.nan, 0)}, [[]]), ({0: (0, 1)}, [[2]]), ({}, [[]])]:
            with self.assertRaises(ValueError):
                Map(points, roads)
