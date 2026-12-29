"""Exercise the installed-style module entry point using isolated file paths."""

import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[1]
SCENE = {
    "name": "A & B <depot>",
    "grid": [".#.", "..."],
    "robots": [{"id": "R", "start": [0, 0], "speed_mps": 0.5}],
    "tasks": [{"id": "A", "cell": [2, 0], "service_s": 0.25}],
}


class CliTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.input = Path(tmp.name) / "case with spaces.json"
        self.output = Path(tmp.name) / "new" / "routes.svg"

    def run_cli(self, *args, status=0):
        result = subprocess.run(
            [sys.executable, "-B", "-m", "task_allocation", self.input, *args],
            cwd=ROOT, capture_output=True, encoding="utf-8", timeout=15,
            env={**os.environ, "PYTHONUTF8": "1"},
        )
        self.assertEqual(result.returncode, status, result.stderr)
        if status:
            self.assertIn("error:", result.stderr)
            self.assertNotIn("Traceback", result.stderr)
            self.assertEqual(result.stdout, "")
        else:
            self.assertEqual(result.stderr, "")
        return result

    def test_json_and_standalone_svg(self):
        self.input.write_text(json.dumps(SCENE), encoding="utf-8")
        result = self.run_cli("--svg", self.output)
        report = json.loads(result.stdout)
        self.assertEqual(report["name"], SCENE["name"])
        self.assertEqual(report["cell_size_m"], 1)
        self.assertFalse(report["return_to_base"])
        self.assertEqual(report["optimal"]["makespan_s"], 8.25)
        self.assertEqual(report["optimal"]["routes"][0]["path"],
                         [[0, 0], [0, 1], [1, 1], [2, 1], [2, 0]])
        svg = ElementTree.parse(self.output).getroot()
        self.assertEqual(svg.tag, "{http://www.w3.org/2000/svg}svg")
        self.assertIn(SCENE["name"], "".join(svg.itertext()))
        self.assertEqual(result.stdout, self.run_cli().stdout)

    def test_keeps_existing_output_and_input(self):
        text = json.dumps(SCENE)
        self.input.write_text(text, encoding="utf-8")
        self.output.parent.mkdir()
        self.output.write_text("existing", encoding="utf-8")
        for target in (self.input, self.output):
            self.run_cli("--svg", target, status=2)
        self.assertEqual(self.input.read_text(encoding="utf-8"), text)
        self.assertEqual(self.output.read_text(encoding="utf-8"), "existing")

    def test_invalid_input_leaves_no_partial_output(self):
        self.run_cli("--svg", self.output, status=2)  # missing file
        for bad in (
            b'{"grid":', b'\xff',
            json.dumps({**SCENE, "grid": [".#."]}).encode(),
            json.dumps(SCENE).replace("0.25", "NaN").encode(),
            json.dumps(SCENE).replace("0.25", "1e9999999999999999999999").encode(),
            json.dumps(SCENE).replace('"R"', '"R", "id": "R"').encode(),
        ):
            with self.subTest(input=bad):
                self.input.write_bytes(bad)
                self.run_cli("--svg", self.output, status=2)
                self.assertFalse(self.output.exists())

    def test_speed_difference_below_float_resolution(self):
        # Rounding the input to a float before route selection would lose the tie-break.
        self.input.write_text(
            '{"grid":[".."],"robots":['
            '{"id":"A","start":[0,0],"speed_mps":1.00000000000000000001},'
            '{"id":"B","start":[0,0],"speed_mps":1}],'
            '"tasks":[{"id":"T","cell":[1,0],"service_s":0}]}', encoding="utf-8")
        report = json.loads(self.run_cli().stdout)
        for method in ("optimal", "greedy"):
            self.assertEqual([r["tasks"] for r in report[method]["routes"]], [["T"], []])
