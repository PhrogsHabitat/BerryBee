#!/usr/bin/env python3
"""Convert a PedroPathing Java export into a Purple autonomous.

Usage:
    python PedroToPurple.py [visualizer-export.java] [-o OutputAuto.java]

With no input file, paste the complete generated class and finish with Ctrl-D
(macOS/Linux) or Ctrl-Z followed by Enter (Windows). This parser recognizes
PoseFactory/Path-returning-method exports and legacy BezierLine/BezierCurve
pathBuilder exports. It reads Java text only; it does not execute pasted source.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Segment:
    name: str
    points: list[str]
    is_curve: bool
    source_order: int
    start_pose: str | None = None
    end_pose: str | None = None


def matching_delimiter(source: str, open_index: int, opening: str = "(", closing: str = ")") -> int | None:
    depth = 0
    quote = None
    escaped = False
    line_comment = False
    block_comment = False
    index = open_index
    while index < len(source):
        char = source[index]
        following = source[index + 1] if index + 1 < len(source) else ""
        if line_comment:
            if char == "\n":
                line_comment = False
        elif block_comment:
            if char == "*" and following == "/":
                block_comment = False
                index += 1
        elif quote:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == quote:
                quote = None
        elif char in ("'", '"'):
            quote = char
        elif char == "/" and following == "/":
            line_comment = True
            index += 1
        elif char == "/" and following == "*":
            block_comment = True
            index += 1
        elif char == opening:
            depth += 1
        elif char == closing:
            depth -= 1
            if depth == 0:
                return index
        index += 1
    return None


def split_args(text: str) -> list[str]:
    args = []
    start = 0
    stack = []
    matching = {")": "(", "]": "[", "}": "{", ">": "<"}
    quote = None
    escaped = False
    for index, char in enumerate(text):
        if quote:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == quote:
                quote = None
        elif char in ("'", '"'):
            quote = char
        elif char in "(<[{":
            stack.append(char)
        elif char in ")>]}" and stack and stack[-1] == matching[char]:
            stack.pop()
        elif char == "," and not stack:
            args.append(text[start:index].strip())
            start = index + 1
    tail = text[start:].strip()
    if tail:
        args.append(tail)
    return args


def normalize_number(value: str) -> str:
    value = value.strip()
    value = re.sub(r"[fFdD]$", "", value)
    try:
        return format(float(value), ".12g")
    except ValueError:
        return value


def java_identifier(value: str) -> bool:
    return bool(re.fullmatch(r"[A-Za-z_$][\w$]*", value.strip()))


def parse_pose_factory(source: str) -> tuple[dict[str, str], str | None, dict[str, tuple[str, str, str | None]]]:
    factory_match = re.search(r"PoseFactory\.(degrees|radians)\s*\(\s*\)", source)
    units = factory_match.group(1) if factory_match else None
    poses: dict[str, str] = {}
    coords: dict[str, tuple[str, str, str | None]] = {}
    start_name = None
    declaration = re.compile(
        r"\bPose\s+(?P<name>[A-Za-z_$][\w$]*)\s*=\s*(?:[A-Za-z_$][\w$]*\.)?of\s*\("
    )
    for match in declaration.finditer(source):
        open_index = source.find("(", match.start())
        close_index = matching_delimiter(source, open_index)
        if close_index is None:
            continue
        args = split_args(source[open_index + 1:close_index])
        if len(args) < 2:
            continue
        x, y = normalize_number(args[0]), normalize_number(args[1])
        heading = normalize_number(args[2]) if len(args) > 2 else None
        if heading is None:
            pose_expr = f"new Pose({x}, {y})"
        elif units == "degrees":
            pose_expr = f"new Pose({x}, {y}, Math.toRadians({heading}))"
        else:
            pose_expr = f"new Pose({x}, {y}, {heading})"
        name = match.group("name")
        poses[name] = pose_expr
        coords[name] = (x, y, heading)
        if name.lower() == "start":
            start_name = name
    return poses, start_name, coords


def find_method_body(source: str, opening_brace: int) -> str | None:
    close = matching_delimiter(source, opening_brace, "{", "}")
    return None if close is None else source[opening_brace + 1:close]


def extract_current_paths(source: str) -> tuple[list[Segment], dict[str, str], str | None, dict[str, tuple[str, str, str | None]]]:
    poses, start_name, coords = parse_pose_factory(source)
    segments: dict[str, Segment] = {}
    method_pattern = re.compile(r"\bpublic\s+Path\s+(\w+)\s*\(\s*\)\s*\{")
    for method in method_pattern.finditer(source):
        open_brace = source.find("{", method.start())
        body = find_method_body(source, open_brace)
        if body is None:
            continue
        return_match = re.search(r"\breturn\s+(?:Paths\.)?(line|curve)\s*\(", body)
        if not return_match:
            continue
        open_paren = body.find("(", return_match.start())
        close_paren = matching_delimiter(body, open_paren)
        if close_paren is None:
            continue
        points = [arg.strip() for arg in split_args(body[open_paren + 1:close_paren])]
        if len(points) < 2 or not all(java_identifier(point) for point in points):
            continue
        linear_match = re.search(r"\.linear\s*\(", body[close_paren + 1:])
        linear_args = []
        if linear_match:
            linear_open = close_paren + 1 + body[close_paren + 1:].find("(", linear_match.start())
            linear_close = matching_delimiter(body, linear_open)
            if linear_close is not None:
                linear_args = split_args(body[linear_open + 1:linear_close])
        start_pose = linear_args[0] if len(linear_args) > 0 else points[0]
        end_pose = linear_args[1] if len(linear_args) > 1 else points[-1]
        segments[method.group(1)] = Segment(
            name=method.group(1), points=points,
            is_curve=return_match.group(1) == "curve",
            source_order=method.start(), start_pose=start_pose, end_pose=end_pose,
        )

    # The visualizer's sequential calls determine path order.
    routine = re.search(r"\b(?:Command|Runnable)\s+autoRoutine\s*\(\s*\)\s*\{", source)
    ordered_names = []
    if routine:
        body = find_method_body(source, source.find("{", routine.start()))
        if body is not None:
            ordered_names = re.findall(
                r"\bfollow\s*\(\s*follower\s*,\s*(\w+)\s*\(\s*\)\s*\)", body
            )
    ordered = [segments[name] for name in ordered_names if name in segments]
    result = ordered if ordered else sorted(segments.values(), key=lambda segment: segment.source_order)
    return result, poses, start_name, coords


def point_arguments(text: str) -> list[tuple[str, str]]:
    result = []
    for match in re.finditer(r"new\s+Point\s*\(([^()]*)\)", text):
        args = split_args(match.group(1))
        if len(args) >= 2:
            result.append((normalize_number(args[0]), normalize_number(args[1])))
    return result


def extract_legacy_paths(source: str) -> list[Segment]:
    segments = []
    builder = re.compile(
        r"(?P<name>[A-Za-z_$][\w$]*)\s*=\s*follower\.pathBuilder\(\)(?P<body>.*?);",
        re.DOTALL,
    )
    for assignment in builder.finditer(source):
        body = assignment.group("body")
        for geometry in re.finditer(r"new\s+Bezier(Line|Curve)\s*\(", body):
            open_paren = body.find("(", geometry.start())
            close_paren = matching_delimiter(body, open_paren)
            if close_paren is None:
                continue
            points = point_arguments(body[open_paren + 1:close_paren])
            if len(points) >= 2:
                segments.append(Segment(assignment.group("name"),
                    [f"new Pose({x}, {y})" for x, y in points],
                    geometry.group(1) == "Curve", assignment.start() + geometry.start()))
    return sorted(segments, key=lambda segment: segment.source_order)


def make_path_code(segments: list[Segment], poses: dict[str, str], start_name: str | None,
                   coords: dict[str, tuple[str, str, str | None]]) -> dict[str, str]:
    pose_fields = []
    mapped = {}
    for name, expression in poses.items():
        generated_name = "startPose" if name == start_name else "pose" + name[0].upper() + name[1:]
        mapped[name] = generated_name
        pose_fields.append(f"    private final Pose {generated_name} = {expression};")

    # Legacy exports don't declare pose fields; emit concrete Pose fields for every point.
    for segment in segments:
        for point in segment.points:
            if point not in mapped and point.startswith("new Pose("):
                args = split_args(point[len("new Pose("):-1])
                if len(args) >= 2:
                    key = f"legacyPose{len(mapped) + 1}"
                    mapped[point] = key
                    pose_fields.append(f"    private final Pose {key} = {point};")

    declarations = []
    builders = []
    callbacks = []
    path_names = []
    for index, segment in enumerate(segments, start=1):
        variable = f"path{index}"
        path_names.append(variable)
        declarations.append(f"    private PurplePath {variable};")
        if segment.start_pose and segment.end_pose:
            start = mapped.get(segment.start_pose, segment.start_pose)
            end = mapped.get(segment.end_pose, segment.end_pose)
            args = [mapped.get(point, point) for point in segment.points]
            geometry = f"Paths.{'curve' if segment.is_curve else 'line'}({', '.join(args)})"
            expression = f"{geometry}.linear({start}, {end})"
        else:
            args = [mapped.get(point, point) for point in segment.points]
            start, end = args[0], args[-1]
            expression = f"Paths.{'curve' if segment.is_curve else 'line'}({', '.join(args)}).linear({start}, {end})"
        builders.append(
            f'        {variable} = new PurplePath("{segment.name}", {expression}, 0.0)\n'
            f"                .onStart(() -> {variable}OnStart())\n"
            f"                .onComplete(() -> {variable}OnComplete());"
        )
        callbacks.append(
            f"    public void {variable}OnStart()\n    {{\n"
            "        // TODO: Add actions to run when this path starts.\n    }\n\n"
            f"    public void {variable}OnComplete()\n    {{\n"
            "        // TODO: Add actions to run when this path completes.\n    }"
        )

    if start_name and start_name in mapped:
        start_pose_expr = mapped[start_name]
    elif segments and segments[0].start_pose in mapped:
        start_pose_expr = mapped[segments[0].start_pose]
    elif segments and segments[0].points and segments[0].points[0] in mapped:
        start_pose_expr = mapped[segments[0].points[0]]
    else:
        start_pose_expr = "new Pose(56, 10, Math.toRadians(270))"
        pose_fields.insert(0, f"    private final Pose startPose = {start_pose_expr};")

    return {
        "POSE_FIELDS": "\n".join(pose_fields),
        "PATH_DECLARATIONS": "\n".join(declarations),
        "PATH_BUILDERS": "\n\n".join(builders),
        "PATH_ARGUMENTS": ", ".join(path_names),
        "CALLBACK_METHODS": "\n\n".join(callbacks),
        "START_POSE": start_pose_expr,
        "START_X": coords.get(start_name, ("56", "10", None))[0] if start_name else "56",
        "START_Y": coords.get(start_name, ("56", "10", None))[1] if start_name else "10",
    }


def java_class_name(source: str) -> str:
    match = re.search(r"\bpublic\s+class\s+([A-Za-z_$][\w$]*)", source)
    return match.group(1) + "PurpleAuto" if match else "ConvertedPurpleAuto"


def render(source: str, class_name: str, template_path: Path) -> str:
    segments, poses, start_name, coords = extract_current_paths(source)
    if not segments:
        segments = extract_legacy_paths(source)
    if not segments:
        raise ValueError(
            "No supported path methods found. Expected Paths.line/curve methods "
            "or legacy BezierLine/BezierCurve pathBuilder geometry."
        )
    replacements = make_path_code(segments, poses, start_name, coords)
    replacements["CLASS_NAME"] = class_name
    template = template_path.read_text(encoding="utf-8")
    for token, value in replacements.items():
        template = template.replace("{{" + token + "}}", value)

    # Compatibility with the initial template, which had only START_X/START_Y.
    if "{{POSE_FIELDS}}" in template:
        legacy_fields = replacements["POSE_FIELDS"] or (
            f'    private final Pose startPose = {replacements["START_POSE"]};'
        )
        template = template.replace("{{POSE_FIELDS}}", legacy_fields)
    if "{{START_POSE}}" in template:
        template = template.replace("{{START_POSE}}", replacements["START_POSE"])
    if "{{START_X}}" in template or "{{START_Y}}" in template:
        template = template.replace("{{START_X}}", replacements["START_X"])
        template = template.replace("{{START_Y}}", replacements["START_Y"])
        if replacements["POSE_FIELDS"]:
            template = re.sub(
                r"^\s*private final Pose startPose = new Pose\(\{\{START_X\}\}, \{\{START_Y\}\}, Math\.toRadians\(270\)\);\s*$",
                replacements["POSE_FIELDS"], template, flags=re.MULTILINE,
            )
    unresolved = re.findall(r"\{\{[A-Z_]+\}\}", template)
    if unresolved:
        raise ValueError("Template has unfilled placeholders: " + ", ".join(sorted(set(unresolved))))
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

    source = Path(args.input).read_text(encoding="utf-8") if args.input else read_pasted_class()
    class_name = args.class_name or java_class_name(source)
    if not re.fullmatch(r"[A-Za-z_$][\w$]*", class_name):
        parser.error("--class-name must be a valid Java class name")
    template_path = Path(__file__).resolve().parent / "PurpleAutoTemplate.java.template"
    try:
        output = render(source, class_name, template_path)
        count = len(extract_current_paths(source)[0]) or len(extract_legacy_paths(source))
    except (OSError, ValueError) as error:
        print(f"PedroToPurple: {error}", file=sys.stderr)
        return 2

    output_path = Path(args.output) if args.output else Path(f"{class_name}.java")
    output_path.write_text(output, encoding="utf-8")
    print(f"Created {output_path} with {count} PurplePath(s); pose coordinates were emitted as Pose fields.")
    print("Review headings, path geometry, and the generated auto in the FTC project before running it.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
