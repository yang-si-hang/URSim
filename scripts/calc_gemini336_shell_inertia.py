"""Estimate Gemini 336 inertia from a uniform mass distribution over the camera-link mesh."""

import argparse
from pathlib import Path

import numpy as np

from scripts.calc_gemini336_fixture_inertias import load_triangles, properties

DEFAULT_MESH = (
    Path(__file__).resolve().parents[1]
    / "assets/sensors/orbbec/gemini336/meshes/camera_link.STL"
)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mesh", type=Path, default=DEFAULT_MESH)
    parser.add_argument("--mass-kg", type=float, default=0.099)
    parser.add_argument(
        "--offset-m", type=float, nargs=3, default=(-0.01587, -0.025, -0.0125)
    )
    args = parser.parse_args()
    if not np.isfinite(args.mass_kg) or args.mass_kg <= 0:
        parser.error("--mass-kg must be finite and positive")

    # Unlike the fixture meshes, the camera-link STL uses meters.
    triangles = load_triangles(args.mesh, scale=1.0)
    volume, centroid, inertia = properties(triangles, args.mass_kg)
    print(
        "triangles",
        len(triangles),
        "signed_volume_m3",
        volume,
        "bbox_m",
        triangles.min((0, 1)),
        triangles.max((0, 1)),
    )
    print(
        "centroid_mesh_m", centroid, "centroid_camera_link_m", centroid + args.offset_m
    )
    print(
        "rho_kg_m3_assumed", args.mass_kg / volume, "inertia_mesh_com_kgm2\n", inertia
    )


if __name__ == "__main__":
    main()
