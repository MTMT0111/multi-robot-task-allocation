"""Print a comparison of nearest-pair dispatch and exact task allocation."""

import argparse
import json
from pathlib import Path

from . import read_scenario, solve


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("scenario", type=Path, help="UTF-8 scenario JSON")
    parser.add_argument("--svg", type=Path, help="create a new SVG overlay")
    args = parser.parse_args(argv)
    try:
        scenario = read_scenario(args.scenario)
        report = solve(scenario)
        text = json.dumps(report, allow_nan=False, indent=2)
        if args.svg is not None:
            from .plot import render

            figure = render(scenario, report)
            args.svg.parent.mkdir(parents=True, exist_ok=True)
            with args.svg.open("x", encoding="utf-8", newline="\n") as stream:
                stream.write(figure)
    except (OSError, ValueError, ArithmeticError) as exc:
        parser.error(str(exc))
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
