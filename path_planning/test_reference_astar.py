"""Synthetic-grid tests; no simulator or real F2 map required."""
import unittest
import numpy as np
from path_planning.reference_astar import astar


class AStarTests(unittest.TestCase):
    def test_open_grid(self):
        grid = np.ones((5, 5), dtype=bool)
        route = astar(grid, (0, 0), (4, 4))
        self.assertEqual(route, [(i, i) for i in range(5)])

    def test_wall_with_gap(self):
        grid = np.ones((7, 7), dtype=bool)
        grid[:, 3] = False
        grid[5, 3] = True
        route = astar(grid, (1, 1), (1, 5))
        self.assertIn((5, 3), route)
        self.assertTrue(all(grid[cell] for cell in route))

    def test_no_corner_cutting(self):
        grid = np.eye(2, dtype=bool)
        with self.assertRaises(ValueError):
            astar(grid, (0, 0), (1, 1))

    def test_blocked_endpoint(self):
        grid = np.ones((3, 3), dtype=bool)
        grid[0, 0] = False
        with self.assertRaises(ValueError):
            astar(grid, (0, 0), (2, 2))


if __name__ == "__main__":
    unittest.main()
