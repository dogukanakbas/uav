import unittest

from mission_planner.coverage_pattern import lawnmower_waypoints, perimeter_waypoints


class PerimeterWaypointsTests(unittest.TestCase):
    def test_returns_vertices_in_order(self):
        vertices = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
        self.assertEqual(perimeter_waypoints(vertices), vertices)

    def test_coerces_to_float(self):
        self.assertEqual(perimeter_waypoints([(0, 0), (1, 0), (1, 1)]), [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)])


class LawnmowerWaypointsTests(unittest.TestCase):
    def _square(self):
        return [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]

    def test_rejects_non_positive_spacing(self):
        with self.assertRaises(ValueError):
            lawnmower_waypoints(self._square(), 0.0)

    def test_rejects_too_few_vertices(self):
        with self.assertRaises(ValueError):
            lawnmower_waypoints([(0.0, 0.0), (1.0, 1.0)], 1.0)

    def test_covers_a_square_with_multiple_rows(self):
        points = lawnmower_waypoints(self._square(), 5.0)
        # Rows at y=0, y=5, y~10 (nudged inside) -- 3 rows x 2 points each.
        self.assertEqual(len(points), 6)
        row_ys = sorted({round(y, 3) for _, y in points})
        self.assertEqual(len(row_ys), 3)

    def test_all_points_within_bounding_box(self):
        points = lawnmower_waypoints(self._square(), 3.0)
        for x, y in points:
            self.assertGreaterEqual(x, -1e-6)
            self.assertLessEqual(x, 10.0 + 1e-6)
            self.assertGreaterEqual(y, -1e-6)
            self.assertLessEqual(y, 10.0 + 1e-6)

    def test_rows_alternate_direction_boustrophedon(self):
        points = lawnmower_waypoints(self._square(), 5.0)
        # 3 rows of 2 points each: row0 left->right, row1 right->left, row2 left->right.
        row0 = points[0:2]
        row1 = points[2:4]
        row2 = points[4:6]
        self.assertLess(row0[0][0], row0[1][0])
        self.assertGreater(row1[0][0], row1[1][0])
        self.assertLess(row2[0][0], row2[1][0])

    def test_fine_spacing_produces_more_rows_than_coarse_spacing(self):
        coarse = lawnmower_waypoints(self._square(), 5.0)
        fine = lawnmower_waypoints(self._square(), 1.0)
        self.assertGreater(len(fine), len(coarse))

    def test_triangle_does_not_crash_and_stays_in_bounds(self):
        triangle = [(0.0, 0.0), (10.0, 0.0), (5.0, 10.0)]
        points = lawnmower_waypoints(triangle, 2.0)
        self.assertGreater(len(points), 0)
        for x, y in points:
            self.assertGreaterEqual(x, -1e-6)
            self.assertLessEqual(x, 10.0 + 1e-6)


if __name__ == "__main__":
    unittest.main()
