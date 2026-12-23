"""Original course routes for the 40-intersection map."""

from helpers import load_map

MAP_40_ANSWERS = [
    (5, 34, [5, 16, 37, 12, 34]),
    (5, 5, [5]),
    (8, 24, [8, 14, 16, 37, 12, 17, 10, 24]),
]


def test(shortest_path_function):
    """Run the original notebook checks and fail clearly on a mismatch."""
    city = load_map("map-40.json")
    for start, goal, expected in MAP_40_ANSWERS:
        actual = shortest_path_function(city, start, goal)
        if actual != expected:
            raise AssertionError(f"{start} → {goal} returned {actual}, expected {expected}")
    print(f"Verified {len(MAP_40_ANSWERS)} reference routes.")
