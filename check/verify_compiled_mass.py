"""Compare high-level robot link masses with compiled inertia groups."""

from __future__ import annotations

import math
from collections import defaultdict

import motrixsim as mx
import numpy as np

from scripts.control_ur10e import (
    IK_CHAIN_LINKS,
    ROBOT_IDS,
    gravity_compensation_torques,
)
from scripts.inverse_dynamics import build_inverse_dynamics_model
from scripts.view_ur_workcell_preview import build_workcell

MASS_ABSOLUTE_TOLERANCE_KG = 1e-6
MASS_RELATIVE_TOLERANCE = 1e-6
GRAVITY_ABSOLUTE_TOLERANCE_NM = 1e-6


def _descends_from(link: mx.Link, root: mx.Link) -> bool:
    ancestor: mx.Link | None = link
    while ancestor is not None:
        if ancestor.index == root.index:
            return True
        ancestor = ancestor.parent
    return False


def _verify_robot_masses(model: mx.SceneModel, robot_id: str) -> list[str]:
    root_name = f"{robot_id}_{IK_CHAIN_LINKS[robot_id][0]}"
    root = model.get_link(root_name)
    if root is None:
        return [f"{robot_id}: missing root link {root_name}"]

    high_masses: dict[int, float] = defaultdict(float)
    high_names: dict[int, list[str]] = defaultdict(list)
    for link in model.links:
        if not _descends_from(link, root):
            continue
        mapping = model.low.link_low_maps[link.index]
        if mapping.ty != "link":
            continue
        low_index = int(mapping.index)
        mass = float(link.mass)
        if not math.isfinite(mass) or mass < 0.0:
            return [f"{robot_id}: invalid high-level mass {mass} on {link.name}"]
        high_masses[low_index] += mass
        high_names[low_index].append(str(link.name))

    if not high_masses:
        return [f"{robot_id}: no mapped inertia groups below {root_name}"]

    low_inertias = model.low.link_inertias
    failures: list[str] = []
    for low_index, high_mass in sorted(high_masses.items()):
        names = high_names[low_index]
        offset = low_index * 10
        if not 0 <= offset <= len(low_inertias) - 10:
            failures.append(
                f"{robot_id} low index {low_index} links={names}: "
                f"high={high_mass:.9g} kg compiled=missing"
            )
            continue
        low_mass = float(low_inertias[offset])
        if not math.isfinite(low_mass) or low_mass < 0.0:
            failures.append(
                f"{robot_id} low index {low_index} links={names}: "
                f"high={high_mass:.9g} kg invalid compiled={low_mass:.9g} kg"
            )
            continue
        difference = abs(high_mass - low_mass)
        tolerance = MASS_ABSOLUTE_TOLERANCE_KG + (
            MASS_RELATIVE_TOLERANCE * max(abs(high_mass), abs(low_mass))
        )
        if difference > tolerance:
            failures.append(
                f"{robot_id} low index {low_index} links={names}: "
                f"high={high_mass:.9g} kg compiled={low_mass:.9g} kg "
                f"delta={difference:.3g} kg tolerance={tolerance:.3g} kg"
            )
    return failures


def _verify_pad_gravity(model: mx.SceneModel, data: mx.SceneData) -> list[str]:
    dynamics = build_inverse_dynamics_model(model, "ur10e")
    failures: list[str] = []
    for side in ("left", "right"):
        prefix = f"ur10e_gemini336_wrist_robotiq_{side}_"
        compiled = [
            (mass, center, chain)
            for link, chain, mass, center, _ in dynamics.moving_links
            if link.name == f"{prefix}pad"
        ]
        source = []
        base_link = IK_CHAIN_LINKS["ur10e"][0]
        for part in ("follower", "pad", "silicone_pad"):
            link = model.get_link(f"{prefix}{part}")
            if link is None:
                failures.append(
                    f"ur10e {side} pad group missing high-level link {prefix}{part}"
                )
                continue
            chain = mx.ik.IkChain(
                model, end_link=str(link.name), start_link=f"ur10e_{base_link}"
            )
            source.append((float(link.mass), tuple(link.center_of_mass), chain))
        if len(compiled) != 1 or len(source) != 3:
            failures.append(
                f"ur10e {side} pad group expected one compiled group and three source links, "
                f"got {len(compiled)} and {len(source)}"
            )
            continue
        expected = np.asarray(gravity_compensation_torques(model, data, source))
        actual = np.asarray(gravity_compensation_torques(model, data, compiled))
        difference = np.abs(actual - expected)
        if not np.all(np.isfinite(difference)) or np.any(
            difference > GRAVITY_ABSOLUTE_TOLERANCE_NM
        ):
            failures.append(
                f"ur10e {side} pad gravity mismatch: "
                f"max_delta={float(np.max(difference)):.3g} Nm "
                f"tolerance={GRAVITY_ABSOLUTE_TOLERANCE_NM:.3g} Nm"
            )
    return failures


def verify_compiled_masses() -> None:
    """Raise ValueError when compiled mass groups disagree with robot links."""
    model, data = build_workcell(actuation_mode="torque")
    mx.forward_kinematic(model, data)

    failures = [
        failure
        for robot_id in ROBOT_IDS
        for failure in _verify_robot_masses(model, robot_id)
    ]
    failures.extend(_verify_pad_gravity(model, data))
    if failures:
        raise ValueError(
            "Compiled mass consistency check failed:\n- " + "\n- ".join(failures)
        )


def main() -> None:
    verify_compiled_masses()
    print("Compiled robot masses and Robotiq pad gravity: passed")


if __name__ == "__main__":
    main()
