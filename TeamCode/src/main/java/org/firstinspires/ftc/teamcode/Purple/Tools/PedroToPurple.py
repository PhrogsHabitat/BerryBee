#!/usr/bin/env python3
"""Convert a PedroPathing visualizer Java export into a Purple autonomous.

Usage:
    python PedroToPurple.py [visualizer-export.java] [-o OutputAuto.java]

Without an input file, paste the complete generated Java class and finish with
Ctrl-D (macOS/Linux) or Ctrl-Z followed by Enter (Windows). This parser only
reads recognized path geometry; it never executes pasted Java code.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Segment:
    points: list[tuple[str, str]]
    is_curve: bool
    source_order: int
    source_name: str


def clean_number(value: str) -> str:
    value = value.strip()
    value = re.sub(r"[fFdD]$", "", value)
    try:
        return format(float(value), ".12g")
    except ValueError:
        return value


def point_arguments(text: str) -> list[tuple[str, str]]:
    points = []
    for match in re.finditer(r"new\s+Point\s*\(([^()]*)\)", text):
        args = [item.strip() for item in match.group(1).split(",")]
        if len(args) >= 2:
            points.append((clean_number(args[0]), clean_number(args[1])))
    return points


def extract_segments(source: str) -> list[Segment]:
    segments: list[Segment] = []

    builder = re.compile(
        r"(?P<name>[A-Za-z_$][\w$]*)\s*=\s*follower\.pathBuilder\(\)(?P<body>.*?);",
        re.DOTALL,
    )
    for assignment in builder.finditer(source):
        body = assignment.group("body")
        for geometry in re.finditer(r"new\s+Bezier(Line|Curve)\s*\(", body):
            open_paren = body.find("(", geometry.start())
            depth = 0
            close_paren = None
            for index in range(open_paren, len(body)):
                if body[index] == "(":
                    depth += 1
                elif body[index] == ")":
                    depth -= 1
                    if depth == 0:
                        close_paren = index
                        break
            if close_paren is None:
                continue
            points = point_arguments(body[open_paren + 1:close_paren])
            if len(points) >= 2:
                segments.append(Segment(
                    points=points,
                    is_curve=geometry.group(1) == "Curve",
                    source_order=assignment.start() + geometry.start(),
                    source_name=assignment.group("name"),
                ))

    if not segments:
        direct = re.compile(r"Paths\.(line|curve)\s*\(", re.DOTALL)
        for geometry in direct.finditer(source):
            open_paren = source.find("(", geometry.start())
            depth = 0
            close_paren = None
            for index in range(open_paren, len(source)):
                if source[index] == "(":
                    depth += 1
                elif source[index] == ")":
                    depth -= 1
                    if depth == 0:
                        close_paren = index
                        break
            if close_paren is None:
                continue
            points = point_arguments(source[open_paren + 1:close_paren])
            if len(points) >= 2:
                segments.append(Segment(points, geometry.group(1) == "curve",
                                        geometry.start(), "visualizerPath"))

    return sorted(segments, key=lambda segment: segment.source_order)


def java_pose(point: tuple[str, str], heading: str | None = None) -> str:
    x, y = point
    if heading is None:
        return f"new Pose({x}, {y})"
    return f"new Pose({x}, {y}, {heading})"


def make_path_code(segments: list[Segment]) -> tuple[str, str, str, str]:
    declarations = []
    builders = []
    callbacks = []

    for index, segment in enumerate(segments, start=1):
        variable = f"path{index}"
        start, end = segment.points[0], segment.points[-1]
        start_pose, end_pose = java_pose(start), java_pose(end)

        if segment.is_curve and len(segment.points) == 3:
            control = java_pose(segment.points[1])
            path_expression = f"Paths.curve({start_pose}, {control}, {end_pose}).linear({start_pose}, {end_pose})"
        elif segment.is_curve:
            control_points = ", ".join(java_pose(point) for point in segment.points)
            path_expression = f"Paths.curve({control_points}).linear({start_pose}, {end_pose})"
        else:
            path_expression = f"Paths.line({start_pose}, {end_pose}).linear({start_pose}, {end_pose})"

        name = f"{segment.source_name} segment {index}"
        declarations.append(f"    private PurplePath {variable};")
        builders.append(
            f'        {variable} = new PurplePath("{name}", {path_expression}, 0.0)\n'
            f"                .onStart(() -> {variable}OnStart())\n"
            f"                .onComplete(() -> {variable}OnComplete());"
        )
        callbacks.append(
            f"    public void {variable}OnStart()\n"
            "    {\n"
            "        // TODO: Add actions to run when this path starts.\n"
            "    }\n\n"
            f"    public void {variable}OnComplete()\n"
            "    {\n"
            "        // TODO: Add actions to run when this path completes.\n"
            "    }"
        )

    arguments = ", ".join(f"{seg_variable}" for seg_variable in [f"path{i}" for i in range(1, len(segments) + 1)])
    return "\n".join(declarations), "\n\n".join(builders), "\n\n".join(callbacks), arguments


def java_class_name(source: str) -> str:
    match = re.search(r"\bpublic\s+class\s+([A-Za-z_$][\w$]*)", source)
    if match:
        return match.group(1) + "PurpleAuto"
    return "ConvertedPurpleAuto"


def render(source: str, class_name: str, template_path: Path) -> str:
    segments = extract_segments(source)
    if not segments:
        raise ValueError(
            "No supported path geometry found. Expected BezierLine/BezierCurve "
            "segments with new Point(x, y) values, or Paths.line/curve calls."
        )

    declarations, builders, callbacks, path_arguments = make_path_code(segments)
    first_point = segments[0].points[0]
    template = template_path.read_text(encoding="utf-8")
    replacements = {
        "{{CLASS_NAME}}": class_name,
        "{{START_X}}": first_point[0],
        "{{START_Y}}": first_point[1],
        "{{PATH_DECLARATIONS}}": declarations,
        "{{PATH_BUILDERS}}": builders,
        "{{PATH_ARGUMENTS}}": path_arguments,
        "{{CALLBACK_METHODS}}": callbacks,
    }
    for token, value in replacements.items():
        template = template.replace(token, value)
    return template


def read_pasted_class() -> str:
    print("Paste the complete PedroPathing-generated Java class, then press Ctrl-D (Ctrl-Z then Enter on Windows):")
    try:
        return sys.stdin.read()
    except KeyboardInterrupt:
        print("\nCancelled.", file=sys.stderr)
        raise SystemExit(1)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", help="Java export file; omit to paste it interactively")
    parser.add_argument("-o", "--output", help="output Java file (default: <ClassName>.java)")
    parser.add_argument("--class-name", help="name for the generated Java class")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    template_path = script_dir / "PurpleAutoTemplate.java.template"
    source = Path(args.input).read_text(encoding="utf-8") if args.input else read_pasted_class()
    class_name = args.class_name or java_class_name(source)
    if not re.fullmatch(r"[A-Za-z_$][\w$]*", class_name):
        parser.error("--class-name must be a valid Java class name")

    try:
        output = render(source, class_name, template_path)
    except (OSError, ValueError) as error:
        print(f"PedroToPurple: {error}", file=sys.stderr)
        return 2

    output_path = Path(args.output) if args.output else Path(f"{class_name}.java")
    output_path.write_text(output, encoding="utf-8")
    print(f"Created {output_path} with {len(extract_segments(source))} PurplePath(s).")
    print("Review the generated geometry and heading behavior in the FTC project before running it.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
