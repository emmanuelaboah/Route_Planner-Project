"""Reproduce the expansion counts and the route comparison in the README."""

from math import isclose
from pathlib import Path

from helpers import Map, load_map
from student_code import search

INK = "#142E44"
TEAL = "#087A74"
ORANGE = "#C74A1D"
SLATE = "#647C90"


def expansion_totals(city: Map) -> tuple[int, int]:
    """Compare searches over every ordered pair of distinct intersections."""
    astar = dijkstra = 0
    for start in city.intersections:
        for goal in city.intersections:
            if start == goal:
                continue
            a = search(city, start, goal)
            d = search(city, start, goal, algorithm="dijkstra")
            if not isclose(a.cost, d.cost):
                raise AssertionError(f"Costs disagree for {start} → {goal}")
            astar += len(a.expanded)
            dijkstra += len(d.expanded)
    return astar, dijkstra


def draw_map(ax, city, start, goal, path, expanded=(), *, labels=False):
    """Draw the undirected roads in the bundled examples."""
    points = city.intersections
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.margins(0.07)
    for i, neighbors in enumerate(city.roads):
        for j in neighbors:
            if i < j:
                ax.plot(*zip(points[i], points[j], strict=True), color="#C9D5DF", lw=1, zorder=1)
    if path:
        coords = list(zip(*(points[i] for i in path), strict=True))
        ax.plot(*coords, color="white", lw=7, zorder=2)
        ax.plot(*coords, color=ORANGE, lw=4, zorder=3)

    for node, (x, y) in points.items():
        endpoint = node in (start, goal)
        fill = INK if endpoint else TEAL if node in expanded else "white"
        edge = SLATE if fill == "white" else "white"
        ax.scatter(x, y, s=370 if endpoint else 84, color=fill, edgecolor=edge, lw=1.4, zorder=4)
        if endpoint or labels:
            ax.annotate(
                str(node),
                (x, y),
                xytext=(0, 0 if endpoint else 10),
                textcoords="offset points",
                ha="center",
                va="center",
                fontsize=10,
                color="white" if endpoint else INK,
                weight="bold",
                zorder=5,
            )


def comparison_figure(city: Map, start: int, goal: int):
    from matplotlib import pyplot as plt
    from matplotlib.lines import Line2D

    fig, axes = plt.subplots(1, 2, figsize=(11, 6.4), facecolor="white")
    fig.subplots_adjust(left=0.02, right=0.98, top=0.87, bottom=0.12, wspace=0.03)
    for ax, algorithm, label in zip(axes, ("astar", "dijkstra"), ("A*", "Dijkstra"), strict=True):
        result = search(city, start, goal, algorithm=algorithm)
        draw_map(ax, city, start, goal, result.path, result.expanded)
        ax.set_title(label, loc="left", weight="bold", color=INK, fontsize=20, pad=12)
        ax.set_title(f"{len(result.expanded)} expanded", loc="right", color=TEAL, fontsize=16)
    fig.legend(
        handles=[
            Line2D([], [], color=ORANGE, lw=4, label="Shortest route"),
            Line2D([], [], marker="o", ms=10, lw=0, color=TEAL, label="Expanded"),
            Line2D([], [], marker="o", ms=10, lw=0, color=SLATE, mfc="white", label="Unexpanded"),
        ],
        loc="lower center",
        ncols=3,
        frameon=False,
        fontsize=14,
        labelcolor=INK,
    )
    return fig


if __name__ == "__main__":
    city = load_map("map-40.json")
    a, d = expansion_totals(city)
    print(f"A* {a:,}  |  Dijkstra {d:,}  |  {1 - a / d:.1%} fewer expansions")
    figure = comparison_figure(city, 8, 24)
    target = Path(__file__).with_name("docs") / "routes.png"
    target.parent.mkdir(exist_ok=True)
    figure.savefig(target, dpi=150)
