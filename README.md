# A* route planning

How much of a road network does a shortest-path search need to explore? On the [40-intersection map](maps/map-40.json), A* found the same minimum distances as Dijkstra with **71.8% fewer node expansions** across all 1,560 ordered pairs of distinct intersections.

![Route 8 to 24 on the same road network. A* expands 10 intersections and Dijkstra expands 35. Both follow the same orange route.](docs/routes.png)

For the trip from **8 to 24**, both algorithms take the same seven roads. A* expands **10 intersections**. Dijkstra expands **35**, exploring branches to the north and south.

[Explore the notebook](project_notebook.ipynb) · [Read the search implementation](student_code.py) · [Inspect the tests](test_routes.py)

## Try a route

Run from the repository root with Python 3.12 or later. Routing uses only the standard library.

```python
from helpers import load_map
from student_code import search, shortest_path

city = load_map("map-40.json")
print(shortest_path(city, 8, 24))  # [8, 14, 16, 37, 12, 17, 10, 24]

route = search(city, 8, 24)
print(f"{route.cost:.4f} map units, {len(route.expanded)} expanded")
# 1.3649 map units, 10 expanded
```

For a custom map, each row in `intersections` holds a planar coordinate pair. Row `i` of `roads` lists the intersections reachable directly from `i`. Roads can be one-way. Setting the goal equal to the start returns `[start]`, a disconnected pair returns `[]`, and an unknown endpoint raises `KeyError`.

## What the heuristic changes

Each road costs the straight-line distance between its endpoints. Dijkstra ranks candidates by the distance traveled. A* adds the straight-line distance from each candidate to the goal. The triangle inequality guarantees that this estimate cannot exceed the length of any remaining route.

Both searches use the same priority queue and break ties in discovery order. An expansion counts one inspection of a node’s outgoing roads. The goal terminates the search before expansion.

| Search | Expansions from 8 to 24 | Total on the 40-node map | Mean per trip |
| --- | ---: | ---: | ---: |
| A* | 10 | 8,814 | 5.65 |
| Dijkstra | 35 | 31,200 | 20.00 |

## Reproduce the comparison

```sh
python -m unittest discover
uv run --locked --group plot python compare.py
```

The [comparison script](compare.py) checks costs, prints the totals and regenerates the figure. The tests independently compute shortest distances with Floyd–Warshall for 1,700 pairs on the two example maps and 768 pairs on seeded directed graphs. They also check that each route follows valid roads.

To run the notebook, use `uv sync --locked --group notebook` and select the project’s `.venv` kernel.

## Origins

This project began in the Udacity Data Structures and Algorithms Nanodegree. The [original notebook](https://github.com/emmanuelaboah/Route_Planner-Project/blob/9f768734c9756017ada9c1f7e81f87f29d9b995f/project_notebook.ipynb) and [A* implementation reference](https://leetcode.com/problems/shortest-path-in-binary-matrix/discuss/313347/a-search-in-python) document its starting point. The [JSON maps](maps) preserve the course coordinates and neighbor order. The loader resolves both historical map names to these files.
