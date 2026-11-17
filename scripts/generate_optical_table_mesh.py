"""Generate a perforated optical-table visual mesh from the scene specification."""

import math
import struct
from collections.abc import Iterator
from pathlib import Path

LENGTH_M = 1.5
WIDTH_M = 1.0
THICKNESS_M = 0.2
HOLE_DIAMETER_M = 0.006
HOLE_PITCH_M = 0.025
HOLES_X = 58
HOLES_Y = 38
SEGMENTS_PER_HOLE = 16

Vec3 = tuple[float, float, float]
Triangle = tuple[Vec3, Vec3, Vec3]
OUTPUT_DIRECTORY = Path(__file__).resolve().parents[1] / "assets/objects/optical_table"
TOP_OUTPUT_PATH = OUTPUT_DIRECTORY / "optical_table_top_58x38_m6_25mm.stl"
BODY_OUTPUT_PATH = OUTPUT_DIRECTORY / "optical_table_body_58x38_m6_25mm.stl"


def orient_triangle(
    a: Vec3,
    b: Vec3,
    c: Vec3,
    desired_normal: Vec3,
) -> Triangle:
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    normal = (
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    )
    if sum(normal[i] * desired_normal[i] for i in range(3)) < 0:
        return (a, c, b)
    return (a, b, c)


def surface_triangles(z: float, upward: bool) -> Iterator[Triangle]:
    half_cell = HOLE_PITCH_M / 2
    radius = HOLE_DIAMETER_M / 2
    first_x = -(HOLES_X - 1) * HOLE_PITCH_M / 2
    first_y = -(HOLES_Y - 1) * HOLE_PITCH_M / 2
    desired: Vec3 = (0.0, 0.0, 1.0 if upward else -1.0)

    for row in range(HOLES_Y):
        center_y = first_y + row * HOLE_PITCH_M
        for column in range(HOLES_X):
            center_x = first_x + column * HOLE_PITCH_M
            inner: list[Vec3] = []
            outer: list[Vec3] = []
            for index in range(SEGMENTS_PER_HOLE):
                angle = 2 * math.pi * index / SEGMENTS_PER_HOLE
                cosine = math.cos(angle)
                sine = math.sin(angle)
                square_radius = half_cell / max(abs(cosine), abs(sine))
                inner.append((center_x + radius * cosine, center_y + radius * sine, z))
                outer.append(
                    (
                        center_x + square_radius * cosine,
                        center_y + square_radius * sine,
                        z,
                    )
                )

            for index in range(SEGMENTS_PER_HOLE):
                next_index = (index + 1) % SEGMENTS_PER_HOLE
                triangles = (
                    orient_triangle(
                        inner[index], outer[index], outer[next_index], desired
                    ),
                    orient_triangle(
                        inner[index], outer[next_index], inner[next_index], desired
                    ),
                )
                yield from triangles

    x_pattern_min = first_x - half_cell
    x_pattern_max = first_x + (HOLES_X - 1) * HOLE_PITCH_M + half_cell
    y_pattern_min = first_y - half_cell
    y_pattern_max = first_y + (HOLES_Y - 1) * HOLE_PITCH_M + half_cell
    rectangles = (
        (-LENGTH_M / 2, -WIDTH_M / 2, LENGTH_M / 2, y_pattern_min),
        (-LENGTH_M / 2, y_pattern_max, LENGTH_M / 2, WIDTH_M / 2),
        (-LENGTH_M / 2, y_pattern_min, x_pattern_min, y_pattern_max),
        (x_pattern_max, y_pattern_min, LENGTH_M / 2, y_pattern_max),
    )
    for x_min, y_min, x_max, y_max in rectangles:
        p00 = (x_min, y_min, z)
        p10 = (x_max, y_min, z)
        p11 = (x_max, y_max, z)
        p01 = (x_min, y_max, z)
        yield orient_triangle(p00, p10, p11, desired)
        yield orient_triangle(p00, p11, p01, desired)


def hole_wall_triangles() -> Iterator[Triangle]:
    radius = HOLE_DIAMETER_M / 2
    first_x = -(HOLES_X - 1) * HOLE_PITCH_M / 2
    first_y = -(HOLES_Y - 1) * HOLE_PITCH_M / 2

    for row in range(HOLES_Y):
        center_y = first_y + row * HOLE_PITCH_M
        for column in range(HOLES_X):
            center_x = first_x + column * HOLE_PITCH_M
            for index in range(SEGMENTS_PER_HOLE):
                angle = 2 * math.pi * (index + 0.5) / SEGMENTS_PER_HOLE
                desired = (-math.cos(angle), -math.sin(angle), 0.0)
                current_angle = 2 * math.pi * index / SEGMENTS_PER_HOLE
                next_angle = 2 * math.pi * (index + 1) / SEGMENTS_PER_HOLE
                top_current = (
                    center_x + radius * math.cos(current_angle),
                    center_y + radius * math.sin(current_angle),
                    0.0,
                )
                top_next = (
                    center_x + radius * math.cos(next_angle),
                    center_y + radius * math.sin(next_angle),
                    0.0,
                )
                bottom_current = (top_current[0], top_current[1], -THICKNESS_M)
                bottom_next = (top_next[0], top_next[1], -THICKNESS_M)
                yield orient_triangle(top_current, bottom_next, bottom_current, desired)
                yield orient_triangle(top_current, top_next, bottom_next, desired)


def outer_wall_triangles() -> Iterator[Triangle]:
    x_min, x_max = -LENGTH_M / 2, LENGTH_M / 2
    y_min, y_max = -WIDTH_M / 2, WIDTH_M / 2
    z_top, z_bottom = 0.0, -THICKNESS_M
    quads: tuple[tuple[Vec3, Vec3, Vec3, Vec3, Vec3], ...] = (
        (
            (x_max, y_min, z_top),
            (x_max, y_min, z_bottom),
            (x_max, y_max, z_bottom),
            (x_max, y_max, z_top),
            (1.0, 0.0, 0.0),
        ),
        (
            (x_min, y_min, z_top),
            (x_min, y_min, z_bottom),
            (x_min, y_max, z_bottom),
            (x_min, y_max, z_top),
            (-1.0, 0.0, 0.0),
        ),
        (
            (x_min, y_max, z_top),
            (x_min, y_max, z_bottom),
            (x_max, y_max, z_bottom),
            (x_max, y_max, z_top),
            (0.0, 1.0, 0.0),
        ),
        (
            (x_min, y_min, z_top),
            (x_min, y_min, z_bottom),
            (x_max, y_min, z_bottom),
            (x_max, y_min, z_top),
            (0.0, -1.0, 0.0),
        ),
    )
    for p0, p1, p2, p3, normal in quads:
        yield orient_triangle(p0, p1, p2, normal)
        yield orient_triangle(p0, p2, p3, normal)


def top_triangles() -> Iterator[Triangle]:
    yield from surface_triangles(0.0, upward=True)


def body_triangles() -> Iterator[Triangle]:
    yield from surface_triangles(-THICKNESS_M, upward=False)
    yield from hole_wall_triangles()
    yield from outer_wall_triangles()


def top_triangle_count() -> int:
    cell_count = HOLES_X * HOLES_Y
    return 2 * SEGMENTS_PER_HOLE * cell_count + 8


def body_triangle_count() -> int:
    cell_count = HOLES_X * HOLES_Y
    surface_count = 2 * SEGMENTS_PER_HOLE * cell_count
    hole_wall_count = 2 * SEGMENTS_PER_HOLE * cell_count
    border_count = 8
    outer_wall_count = 8
    return surface_count + hole_wall_count + border_count + outer_wall_count


def write_binary_stl(
    path: Path,
    source_triangles: Iterator[Triangle],
    expected_count: int,
) -> int:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as stl_file:
        stl_file.write(b"URSim optical table M6 through-hole mesh".ljust(80, b"\0"))
        stl_file.write(struct.pack("<I", expected_count))
        written = 0
        for triangle in source_triangles:
            a, b, c = triangle
            ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
            ac = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
            normal = (
                ab[1] * ac[2] - ab[2] * ac[1],
                ab[2] * ac[0] - ab[0] * ac[2],
                ab[0] * ac[1] - ab[1] * ac[0],
            )
            length = math.sqrt(sum(component * component for component in normal))
            if length == 0:
                raise ValueError("Generated a degenerate triangle")
            unit_normal = tuple(component / length for component in normal)
            values = (*unit_normal, *a, *b, *c, 0)
            stl_file.write(struct.pack("<12fH", *values))
            written += 1
    if written != expected_count:
        raise ValueError(f"Expected {expected_count} triangles, wrote {written}")
    return written


def main() -> None:
    top_count = write_binary_stl(TOP_OUTPUT_PATH, top_triangles(), top_triangle_count())
    body_count = write_binary_stl(
        BODY_OUTPUT_PATH, body_triangles(), body_triangle_count()
    )
    print(f"Wrote {top_count:,} top-surface triangles to {TOP_OUTPUT_PATH}")
    print(f"Wrote {body_count:,} coated-body triangles to {BODY_OUTPUT_PATH}")


if __name__ == "__main__":
    main()
