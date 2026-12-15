"""Tests the production UR controller boundary and its baseline isolation."""

import motrixsim as mx
import numpy as np
import pytest

from check.controller_architecture import ROOT, RUNTIME_ENTRIES, violations
from check.recording_architecture import (
    PUBLIC_MODULE as RECORDING_PUBLIC_MODULE,
)
from check.recording_architecture import (
    module_violations as recording_module_violations,
)
from check.recording_architecture import (
    public_api_violations,
)
from scripts import record_dataset
from scripts.control_ur10e import read_joint_state
from scripts.ur_controller import JointReference, URWorkcellStepper
from tasks.turn_light_switch.env_server import URSwitchEnv


def test_runtime_entrypoints_use_shared_controller_api() -> None:
    assert all(
        not violations(path.read_text(encoding="utf-8"), str(path.relative_to(ROOT)))
        for path in RUNTIME_ENTRIES
    )


def test_runtime_rejects_legacy_controller_even_when_aliased() -> None:
    source = """
from scripts.control_ur10e import apply_gravity_compensated_pd as legacy
from scripts.ur_controller import create_ur_controllers
def main():
    legacy()
    create_ur_controllers()
"""
    assert any(
        "forbidden legacy" in issue
        for issue in violations(source, "scripts/control_ur10e.py")
    )


def test_runtime_rejects_missing_shared_workcell_step_entrypoint() -> None:
    source = """
from scripts.ur_controller import create_ur_controllers
create_ur_controllers()
"""
    assert any("missing shared workcell step" in issue for issue in violations(source))


def test_runtime_rejects_direct_torque_write_bypass() -> None:
    source = """
from scripts.ur_controller import create_ur_controllers
from scripts.control_ur10e import set_joint_torques
def main():
    create_ur_controllers()
    controller.step()
    set_joint_torques()
"""
    assert any(
        "direct controller bypass" in issue
        for issue in violations(source, "scripts/control_ur10e.py")
    )


def test_runtime_requires_factory_and_step_inside_entrypoint() -> None:
    source = """
from scripts.ur_controller import create_ur_controllers
controllers = create_ur_controllers()
controllers[\"ur10e\"].step()
def main():
    pass
"""
    issues = violations(source, "scripts/control_ur10e.py")
    assert any("missing shared controller factory" in issue for issue in issues)
    assert any("missing shared workcell step" in issue for issue in issues)


def test_runtime_rejects_direct_computed_torque_import() -> None:
    source = """
from scripts.ur_controller import create_ur_controllers
from scripts.inverse_dynamics import URComputedTorque
def main():
    create_ur_controllers()
    controller.step()
"""
    assert any(
        "inverse_dynamics bypasses" in issue
        for issue in violations(source, "scripts/control_ur10e.py")
    )


def test_runtime_rejects_aliased_controller_step_bypass() -> None:
    source = """
from scripts.ur_controller import create_ur_controllers
from scripts.inverse_dynamics import URComputedTorque as Controller
def main():
    create_ur_controllers()
    Controller.torques()
"""
    issues = violations(source, "scripts/control_ur10e.py")
    assert any("inverse_dynamics bypasses" in issue for issue in issues)
    assert any("direct controller bypass" in issue for issue in issues)


def test_runtime_rejects_raw_motrix_step_and_import_alias() -> None:
    for source in (
        """
import motrixsim as sim
def main():
    sim.step(model, data)
""",
        """
from motrixsim import step as advance
def main():
    advance(model, data)
""",
        """
import motrixsim as sim
advance = sim.step
def main():
    advance(model, data)
""",
    ):
        assert any(
            "raw physics step" in issue
            for issue in violations(source, "scripts/control_ur10e.py")
        )


def test_runtime_rejects_raw_step_in_episode_finalization() -> None:
    source = """
import motrixsim as mx
def finalize_episode():
    mx.step(model, data)
"""
    assert any(
        "raw physics step" in issue
        for issue in violations(source, "tasks/turn_light_switch/env_server.py")
    )


def test_force_diagnostic_rejects_raw_and_single_arm_steps() -> None:
    raw_step_source = """
import motrixsim as mx
def validate():
    mx.step(model, data)
"""
    assert any(
        "raw physics step" in issue
        for issue in violations(
            raw_step_source, "scripts/validate_ur_contact_wrench.py"
        )
    )
    single_arm_source = """
def validate():
    controllers["ur10e"].step(request)
"""
    assert any(
        "controller_step" in issue
        for issue in violations(
            single_arm_source, "scripts/validate_ur_contact_wrench.py"
        )
    )


def test_workcell_step_validation_does_not_advance_scene() -> None:
    environment = URSwitchEnv(headless=True)
    try:
        with pytest.raises(ValueError, match="exactly both"):
            URWorkcellStepper(
                environment.model,
                environment.data,
                {"ur10e": environment._controllers["ur10e"]},
            )
        with pytest.raises(ValueError, match="identity"):
            URWorkcellStepper(
                environment.model,
                environment.data,
                {
                    "ur10e": environment._controllers["ur3e"],
                    "ur3e": environment._controllers["ur10e"],
                },
            )
        with pytest.raises(ValueError, match="different scene"):
            URWorkcellStepper(
                environment.model,
                mx.SceneData(environment.model),
                environment._controllers,
            )
        stepper = URWorkcellStepper(
            environment.model, environment.data, environment._controllers
        )
        before_positions = np.asarray(environment.data.dof_pos).copy()
        before_velocities = np.asarray(environment.data.dof_vel).copy()
        ur10e_position = read_joint_state(environment.model, environment.data, "ur10e")[
            0
        ]
        with pytest.raises(ValueError, match="finite"):
            stepper.step_ur_workcell(
                sim_time_s=environment._sim_time_s,
                ur10e_reference=JointReference(ur10e_position),
                ur3e_reference=JointReference((float("nan"),) * 6),
            )
        np.testing.assert_array_equal(environment.data.dof_pos, before_positions)
        np.testing.assert_array_equal(environment.data.dof_vel, before_velocities)
    finally:
        environment.close()


def test_force_diagnostic_is_a_formal_runtime_entrypoint() -> None:
    assert any(path.name == "validate_ur_contact_wrench.py" for path in RUNTIME_ENTRIES)
    path = next(
        path for path in RUNTIME_ENTRIES if path.name == "validate_ur_contact_wrench.py"
    )
    assert not violations(path.read_text(encoding="utf-8"), str(path.relative_to(ROOT)))


def test_light_switch_environment_executes_shared_controller() -> None:
    environment = URSwitchEnv(headless=True)
    try:
        target = list(read_joint_state(environment.model, environment.data, "ur10e")[0])
        environment._step_controlled(target)
        assert np.isfinite(environment.data.actuator_ctrls).all()
        environment._sim_time_s += 0.002
        environment.reset(seed=0)
        target = list(read_joint_state(environment.model, environment.data, "ur10e")[0])
        environment._step_controlled(target)
        assert np.isfinite(environment.data.actuator_ctrls).all()
    finally:
        environment.close()


def test_episode_finalization_holds_closed_loop_and_is_idempotent() -> None:
    environment = URSwitchEnv(headless=True)
    try:
        _, info = environment.reset(seed=0)
        episode_id = info["task_status"]["episode_id"]
        start_time = environment._sim_time_s
        result = environment.finalize_episode(expected_episode_id=episode_id)
        assert np.isclose(environment._sim_time_s - start_time, 0.5)
        assert result["phase"] == "complete"
        assert result["environment_success"] is False
        assert environment.finalize_episode(expected_episode_id=episode_id) == result
        environment.request_stop(expected_episode_id=episode_id)
        _, stopped_info = environment.observe()
        assert stopped_info["task_status"] == result
        rejected = environment.move_to(
            target_pose=environment._tcp_pose_base().tolist(),
            expected_episode_id=episode_id,
        )
        assert rejected["status"] == "rejected"
        assert "switch_diagnostic" not in rejected
        with pytest.raises(ValueError, match="episode"):
            environment.finalize_episode(expected_episode_id="stale")
    finally:
        environment.close()


def test_episode_finalization_requires_switch_release_at_target(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    environment = URSwitchEnv(headless=True)
    try:
        _, info = environment.reset(seed=0)
        episode_id = info["task_status"]["episode_id"]
        target_angle = environment._target_switch_angle()
        environment.model.get_joint("light_switch_JNT_socket_switch").set_dof_pos(
            environment.data, [target_angle]
        )
        monkeypatch.setattr(environment, "_switch_released", lambda: False)
        still_contact = environment.finalize_episode(expected_episode_id=episode_id)
        assert still_contact["environment_success"] is False

        _, info = environment.reset(seed=0)
        environment.model.get_joint("light_switch_JNT_socket_switch").set_dof_pos(
            environment.data, [target_angle]
        )
        monkeypatch.setattr(environment, "_switch_released", lambda: True)
        released = environment.finalize_episode(
            expected_episode_id=info["task_status"]["episode_id"]
        )
        assert released["environment_success"] is True
    finally:
        environment.close()


def test_recording_architecture_rejects_direct_mcap_imports() -> None:
    source = "import os, mcap.writer as episode_writer\n"

    assert recording_module_violations(source, "tasks/sample.py") == [
        "only scripts/record_dataset.py may import MCAP"
    ]


def test_recording_architecture_rejects_internal_writer_imports_without_exemptions() -> (
    None
):
    source = "from scripts.record_dataset import McapEpisodeWriter as Session\nSession(path)\n"

    assert recording_module_violations(source, "tasks/sample.py") == [
        "use open_mcap_episode instead of the internal MCAP writer"
    ]


def test_all_recorders_use_the_single_public_episode_writer_interface() -> None:
    source = "from scripts.record_dataset import open_mcap_episode\nopen_mcap_episode(path)\n"

    assert not recording_module_violations(source, "tasks/sample.py")
    for filename in (
        "tasks/turn_light_switch/env_server.py",
        "tasks/turn_light_switch/record_precontact_to_contact.py",
        "tasks/turn_light_switch/record_press_diagnostic.py",
    ):
        source = (record_dataset.ROOT / filename).read_text(encoding="utf-8")
        assert not recording_module_violations(source, filename)


def test_public_recording_api_requires_config_and_validates_before_runtime() -> None:
    source = (record_dataset.ROOT / RECORDING_PUBLIC_MODULE).read_text(encoding="utf-8")

    assert not public_api_violations(source)


def test_public_recording_api_rejects_config_default() -> None:
    source = """
def parse_config(path):
    pass
def record_episode(config_path=None):
    parse_config(config_path)
def main():
    pass
"""

    assert any(
        "must require config_path" in issue for issue in public_api_violations(source)
    )
