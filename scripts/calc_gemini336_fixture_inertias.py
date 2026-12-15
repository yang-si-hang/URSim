"""Calculate uniform-mass properties from closed binary STL fixture meshes."""

import argparse
import struct
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

# Historical installed masses and mesh-to-body offsets are in kg and m.
FIXTURES = (
    (
        "gemini336_wrist_fixture",
        ROOT
        / Path(
            "assets/objects/fixtures/gemini336_wrist_fixture/motrixsim/gemini_336_wrist_fixture-v1.STL"
        ),
        0.05,
        np.array([-0.03, -0.03, 0.0]),
    ),
    (
        "ur3e_gemini336_base_fixture",
        ROOT
        / Path(
            "assets/objects/fixtures/ur3e_gemini336_base_mount/motrixsim/gemini_336_base_fixture-v1.STL"
        ),
        0.02,
        np.zeros(3),
    ),
)


def load_triangles(path: Path, *, scale: float = 0.001) -> np.ndarray:
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    triangles = np.empty((count, 3, 3), dtype=np.float64)
    for face in range(count):
        offset = 84 + face * 50
        for vertex, byte_offset in enumerate((12, 24, 36)):
            triangles[face, vertex] = struct.unpack_from(
                "<3f", data, offset + byte_offset
            )
    return triangles * scale


def validate_closed_mesh(triangles: np.ndarray) -> None:
    edge_counts: Counter[tuple[tuple[float, ...], tuple[float, ...]]] = Counter()
    for triangle in triangles:
        vertices = [tuple(np.round(vertex, 8)) for vertex in triangle]
        for start, end in (
            (vertices[0], vertices[1]),
            (vertices[1], vertices[2]),
            (vertices[2], vertices[0]),
        ):
            edge_counts[tuple(sorted((start, end)))] += 1
    if not edge_counts or any(count != 2 for count in edge_counts.values()):
        raise ValueError("STL must be a closed 2-manifold mesh")


def properties(
    triangles: np.ndarray, mass: float
) -> tuple[float, np.ndarray, np.ndarray]:
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    signed_tetra_volumes = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    volume = float(signed_tetra_volumes.sum())
    centroid = np.sum(signed_tetra_volumes[:, None] * (a + b + c), axis=0) / (
        4.0 * volume
    )

    tetra_vertices = np.stack((np.zeros_like(a), a, b, c), axis=1)
    second_moment = np.zeros((3, 3))
    for row in range(3):
        for column in range(3):
            same_vertex = np.sum(
                tetra_vertices[:, :, row] * tetra_vertices[:, :, column], axis=1
            )
            cross_vertices = np.zeros(len(a))
            for first in range(4):
                for second in range(4):
                    if first != second:
                        cross_vertices += (
                            tetra_vertices[:, first, row]
                            * tetra_vertices[:, second, column]
                        )
            second_moment[row, column] = np.sum(
                signed_tetra_volumes * (2.0 * same_vertex + cross_vertices) / 20.0
            )

    inertia_origin = np.trace(second_moment) * np.eye(3) - second_moment
    inertia_centroid = inertia_origin - volume * (
        (centroid @ centroid) * np.eye(3) - np.outer(centroid, centroid)
    )
    return volume, centroid, inertia_centroid * (mass / volume)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mesh", type=Path)
    parser.add_argument("--mass-kg", type=float)
    parser.add_argument("--offset-m", type=float, nargs=3)
    args = parser.parse_args()
    fixtures = FIXTURES
    if args.mesh is not None:
        if args.mass_kg is None or not np.isfinite(args.mass_kg) or args.mass_kg <= 0:
            parser.error("--mesh requires a finite positive --mass-kg")
        offset = np.zeros(3) if args.offset_m is None else np.asarray(args.offset_m)
        fixtures = ((args.mesh.stem, args.mesh, args.mass_kg, offset),)
    elif args.mass_kg is not None or args.offset_m is not None:
        parser.error("--mass-kg and --offset-m require --mesh")
    for name, mesh_path, mass, geom_offset in fixtures:
        triangles = load_triangles(mesh_path)
        validate_closed_mesh(triangles)
        volume, centroid, inertia = properties(triangles, mass)
        print(name)
        print(
            f"  triangles: {len(triangles)} (closed mesh: true; every edge shared by two faces)"
        )
        print(f"  volume_m3: {volume:.12g}")
        print(f"  bbox_min_m: {triangles.min(axis=(0, 1)).tolist()}")
        print(f"  bbox_max_m: {triangles.max(axis=(0, 1)).tolist()}")
        print(f"  mass_kg: {mass:.12g}")
        print(f"  body_com_m: {(centroid + geom_offset).tolist()}")
        print(f"  inertia_body_axes_kg_m2: {inertia.tolist()}")
        print(f"  equivalent_density_kg_m3: {mass / volume:.12g}")


if __name__ == "__main__":
    main()
