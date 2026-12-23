"""Shortest routes on directed graphs with Euclidean edge costs.

Original implementation reference
https://leetcode.com/problems/shortest-path-in-binary-matrix/discuss/313347/a-search-in-python
"""

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from math import hypot, inf
from typing import Literal

from helpers import Map


@dataclass(frozen=True)
class SearchResult:
    """Expanded nodes are recorded when their outgoing roads are inspected."""

    path: tuple[int, ...]
    cost: float
    expanded: tuple[int, ...]


def distance(x1: tuple[float, float], x2: tuple[float, float]) -> float:
    return hypot(x1[0] - x2[0], x1[1] - x2[1])


def reconstruct_path(came_from: dict[int, int], start: int, end: int) -> list[int]:
    path = [end]
    while path[-1] != start:
        path.append(came_from[path[-1]])
    return path[::-1]


def search(
    city: Map, start: int, goal: int, *, algorithm: Literal["astar", "dijkstra"] = "astar"
) -> SearchResult:
    """Find a shortest route, returning an empty path and infinite cost if unreachable."""
    if algorithm not in ("astar", "dijkstra"):
        raise ValueError("Choose 'astar' or 'dijkstra'")
    points = city.intersections
    for node in (start, goal):
        if node not in points:
            raise KeyError(node)

    def remaining(node: int) -> float:
        return distance(points[node], points[goal]) if algorithm == "astar" else 0.0

    # Break ties by discovery order in both searches.
    sequence = count()
    frontier = [(remaining(start), next(sequence), 0.0, start)]
    costs = {start: 0.0}
    parents = {}
    expanded = []

    while frontier:
        _, _, cost, node = heappop(frontier)
        if cost > costs[node]:
            continue
        if node == goal:
            path = reconstruct_path(parents, start, goal)
            return SearchResult(tuple(path), cost, tuple(expanded))

        expanded.append(node)
        for neighbor in city.roads[node]:
            candidate = cost + distance(points[node], points[neighbor])
            if candidate < costs.get(neighbor, inf):
                costs[neighbor] = candidate
                parents[neighbor] = node
                priority = candidate + remaining(neighbor)
                heappush(frontier, (priority, next(sequence), candidate, neighbor))
    return SearchResult((), inf, tuple(expanded))


def shortest_path(M: Map, start: int, goal: int) -> list[int]:
    """Return the A* route as a list, or [] for disconnected endpoints."""
    return list(search(M, start, goal).path)
