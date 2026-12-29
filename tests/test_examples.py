"""Replay both dispatch decisions and the published route diagrams."""

from pathlib import Path
import unittest
from xml.etree import ElementTree as ET

from task_allocation import read_scenario, solve
from task_allocation.plot import render
from tools.make_pillars import coarsen


ROOT = Path(__file__).resolve().parents[1]


class Examples(unittest.TestCase):
    def test_clearance_uses_tile_edges_and_treats_unknown_as_blocked(self):
        pixels = bytearray([254] * 20 * 20)
        self.assertEqual(coarsen(pixels, 20, 20),
                         ["#####", "#...#", "#...#", "#...#", "#####"])
        # Top-left of the center tile is (8, 8). This pixel ends at x=5,
        # exactly three fine cells from the tile, so a 15 cm disk touches.
        for gray in (0, 205, 206):
            pixels[8 * 20 + 4] = gray
            self.assertEqual(coarsen(pixels, 20, 20)[2][2], "." if gray == 206 else "#")
        pixels[4 * 20 + 4] = 0
        self.assertEqual(coarsen(pixels, 20, 20)[2][2], ".")  # Diagonal distance exceeds 15 cm.

    def check_case(self, case, expected):
        data = read_scenario(ROOT / "examples" / f"{case}.json")
        report = solve(data)
        tasks = {t["id"]: t for t in data["tasks"]}
        for key, (duration, distance, orders) in expected.items():
            plan = report[key]
            self.assertEqual(plan["makespan_s"], duration)
            self.assertAlmostEqual(plan["total_distance_m"], distance)
            self.assertEqual([r["tasks"] for r in plan["routes"]], [list(s) for s in orders])
            self.assertCountEqual([t for route in plan["routes"] for t in route["tasks"]], tasks.keys())
            for robot, route in zip(data["robots"], plan["routes"], strict=True):
                path = route["path"]
                self.assertEqual(path[0], robot["start"])
                for (x, y), (u, v) in zip(path, path[1:]):
                    self.assertEqual(abs(u - x) + abs(v - y), 1)
                    self.assertEqual(data["grid"][v][u], ".")
                elapsed = 0
                step = data["cell_size_m"] / robot["speed_mps"]
                for visit in route["visits"]:
                    task = tasks[visit["task_id"]]
                    self.assertTrue(set(task["requires"]) <= set(robot["capabilities"]))
                    self.assertEqual(path[visit["path_index"]], task["cell"])
                    arrival = step * visit["path_index"] + elapsed
                    self.assertAlmostEqual(visit["arrival_s"], arrival)
                    self.assertAlmostEqual(visit["finish_s"], arrival + task["service_s"])
                    elapsed += task["service_s"]
                self.assertAlmostEqual(route["finish_s"], elapsed + step * (len(path) - 1))
                stop = robot["start"] if data["return_to_base"] else tasks[route["tasks"][-1]]["cell"]
                self.assertEqual(path[-1], stop)

        svg = render(data, report)
        self.assertEqual(svg.encode(), (ROOT / "docs" / f"{case}.svg").read_bytes())
        labels = " ".join(ET.fromstring(svg).itertext())
        self.assertIn("Return to base" if data["return_to_base"] else "Finish at last task", labels)
        self.assertIn(f'{report["savings_s"]:g} s', labels)
        return data

    def test_pillars_third_robot_takes_two_inspections(self):
        data = self.check_case("pillars", {
            "greedy": (98, 19.2, ["FABC", "GED", ""]),
            "optimal": (68, 21.6, ["ABF", "CD", "EG"]),
        })
        self.assertEqual(sum(row.count(".") for row in data["grid"]), 249)
        self.assertEqual(data["cell_size_m"], 0.2)
        self.assertTrue(data["return_to_base"])

    def test_depot_long_service_moves_second_task_to_other_robot(self):
        data = self.check_case("depot", {
            "greedy": (21, 9, ["AB", "CD"]),
            "optimal": (17, 11, ["A", "DCB"]),
        })
        self.assertFalse(data["return_to_base"])

    def test_colocated_tasks_zero_time_and_xml_escaping(self):
        data = dict(name="<Demo> & test", grid=["."],
                    robots=[dict(id="R&1", start=[0, 0], speed_mps=1)],
                    tasks=[dict(id=n, cell=[0, 0], service_s=0) for n in ("<A>", "长任务")])
        svg = render(data, solve(data))
        labels = " ".join(ET.fromstring(svg).itertext())
        for value in ("<Demo> & test", "R&1", "<A>", "长任务", "Zero baseline"):
            self.assertIn(value, labels)
        self.assertNotIn("<Demo>", svg)
