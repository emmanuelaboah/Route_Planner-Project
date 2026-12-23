"""Load planar road maps without importing any plotting dependencies."""

import json
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

_MAPS = Path(__file__).with_name("maps")


@dataclass
class Map:
    """Roads are outgoing neighbor IDs, indexed by intersection ID."""

    intersections: dict[int, tuple[float, float]]
    roads: list[list[int]]

    def __post_init__(self):
        if self.intersections.keys() != set(range(len(self.roads))):
            raise ValueError("Expected one road list for each consecutive ID starting at 0")
        for node, point in self.intersections.items():
            if len(point) != 2 or not all(type(x) in (int, float) and isfinite(x) for x in point):
                raise ValueError(f"Expected two finite coordinates at intersection {node}")
            if any(type(j) is not int or j not in self.intersections for j in self.roads[node]):
                raise ValueError(f"Unknown neighbor at intersection {node}")

    def save(self, filename):
        """Write a JSON map with coordinates in intersection ID order."""
        path = Path(filename)
        if path.suffix != ".json":
            raise ValueError("Save maps as .json files")
        points = [self.intersections[i] for i in range(len(self.roads))]
        data = {"intersections": points, "roads": self.roads}
        path.write_text(json.dumps(data, allow_nan=False) + "\n", encoding="utf-8")


def load_map(name):
    """Read a JSON file or resolve a bundled example by its original filename."""
    path = Path(name)
    if str(path) in {"map-10.pickle", "map-40.pickle", "map-10.json", "map-40.json"}:
        path = _MAPS / path.with_suffix(".json")
    if path.suffix != ".json":
        raise ValueError("Expected a JSON map")
    data = json.loads(path.read_text(encoding="utf-8"))
    for key in ("intersections", "roads"):
        rows = data.get(key) if isinstance(data, dict) else None
        if not isinstance(rows, list) or not all(isinstance(row, list) for row in rows):
            raise ValueError(f"Expected an array of arrays for {key}")
    points = {i: tuple(point) for i, point in enumerate(data["intersections"])}
    return Map(points, data["roads"])


def show_map(M, start=None, goal=None, path=None):
    """Draw a bundled map in a notebook with the optional plotting dependencies."""
    from matplotlib import pyplot as plt

    from compare import draw_map

    fig, ax = plt.subplots(figsize=(6, 6))
    draw_map(ax, M, start, goal, path or (), labels=True)
    return fig
