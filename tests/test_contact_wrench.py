"""Focused checks for the MotrixSim flange contact-wrench sampler."""

from threading import RLock

import motrixsim as mx
import numpy as np
import pytest

from scripts.contact_wrench import (
    ContactWrenchReading,
    ContactWrenchSensor,
)
from scripts.view_ur_workcell_preview import build_workcell
from tasks.turn_light_switch.env_server import TCP_LINK, URSwitchEnv


@pytest.mark.parametrize("contact", ["ground", "internal", "mixed", "upstream"])
def test_physical_contact_wrench_and_boundary(contact: str) -> None:
    has_floor = contact in ("ground", "mixed")
    gravity = 'gravity="0 0 -9.81"' if has_floor else 'gravity="0 0 0"'
    floor = '<geom type="plane" name="floor" size="1 1 .1"/>' if has_floor else ""
    tool_height = 0.08 if contact == "ground" else 0.25
    slide_axis = "0 0 1" if contact == "ground" else "1 0 0"
    internal = (
        '<body name="other_finger" pos=".08 .01 0">'
        '<joint type="slide" axis="1 0 0"/><geom name="other_tip" size=".05" mass="1"/>'
        "</body>"
        if contact in ("internal", "mixed")
        else ""
    )
    extra_tip = (
        '<body name="ground_finger" pos="-.18 0 -.21">'
        '<joint type="slide" axis="0 0 1"/><geom name="ground_tip" size=".05" mass="1"/>'
        "</body>"
        if contact == "mixed"
        else ""
    )
    upstream = (
        '<body name="arm_proxy" pos=".28 0 .25"><geom name="arm" size=".05"/></body>'
        if contact == "upstream"
        else ""
    )
    model = mx.load_mjcf_str(f"""
        <mujoco>
          <option timestep=".002" {gravity}/>
          <worldbody>{floor}
            <body name="ur10e_base">
              <body name="ur10e_flange">
                <body name="gemini336_wrist_fixture" pos=".2 0 {tool_height}">
                  <body name="camera_link"/>
                  <body name="robotiq_base_mount">
                    <joint name="probe_slide" type="slide" axis="{slide_axis}"/>
                    <geom name="contact_tip" size=".05" mass="1"/>
                  </body>
                  {internal}
                  {extra_tip}
                </body>
              </body>
              {upstream}
            </body>
          </worldbody>
        </mujoco>
    """)
    data = mx.SceneData(model)
    sensor = ContactWrenchSensor(model)
    sensor.enable_reports()
    steps = 500 if contact == "ground" else 1
    model.step_n(data, steps)
    reading = sensor.sample(
        data, finished_step_time_s=steps * 0.002, active_tcp_rotation_world=np.eye(3)
    )
    assert model.get_contact_query(data).num_contacts == (
        2 if contact == "mixed" else 1
    )
    assert reading.torque_may_have_residual is (contact == "mixed")

    # Use the physical test scene without launching the task's camera renderer.
    env = object.__new__(URSwitchEnv)
    env.model = model
    env.data = data
    env._lock = RLock()
    env._episode_id = "contact-test"
    env._links = {TCP_LINK: sensor.flange.index}
    env._sim_time_s = reading.sim_time_s
    env._contact_wrench_sensor = sensor
    env._contact_wrench_sample = None
    expected = {
        "status": "ok",
        "sim_time_s": reading.sim_time_s,
        "frame": "tcp",
        "force_n": list(reading.force_tcp_n),
        "torque_nm": list(reading.torque_flange_tcp_nm),
    }
    assert env.read_contact_wrench(expected_episode_id="contact-test") == {
        "status": "unavailable"
    }
    env._sample_contact_wrench()
    assert env.read_contact_wrench(expected_episode_id="contact-test") == expected
    if contact == "mixed":
        expected["torque_may_have_residual"] = True
    assert (
        env.read_contact_wrench(
            expected_episode_id="contact-test", include_diagnostics=True
        )
        == expected
    )
    if contact == "mixed":
        env._sim_time_s = float("nan")
        env._sample_contact_wrench()
        assert env.read_contact_wrench(
            expected_episode_id="contact-test", include_diagnostics=True
        ) == {"status": "invalid"}

    if contact == "ground":
        assert reading.force_world_n == pytest.approx((0.0, 0.0, 9.81), abs=1e-5)
        assert reading.torque_flange_world_nm == pytest.approx(
            (0.0, -1.962, 0.0), abs=1e-5
        )
        assert sensor.contacting_tool_geom_pairs(data) == (("contact_tip", "floor"),)
        rotated = sensor.sample(
            data,
            finished_step_time_s=1.0,
            active_tcp_rotation_world=np.asarray(
                ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
            ),
        )
        assert rotated.torque_flange_tcp_nm == pytest.approx(
            (-1.962, 0.0, 0.0), abs=1e-5
        )
        slide = model.get_joint("probe_slide")
        assert slide is not None
        slide.set_dof_pos(data, [0.15])
        data.set_dof_vel([0.0])
        mx.step(model, data)
        released = sensor.sample(
            data, finished_step_time_s=1.002, active_tcp_rotation_world=np.eye(3)
        )
        assert released.force_world_n == (0.0, 0.0, 0.0)
        assert released.torque_flange_world_nm == (0.0, 0.0, 0.0)

    elif contact == "internal":
        per_link = model.get_link_net_contact_forces(data, indices=sensor.tool_link_ids)
        assert np.count_nonzero(np.linalg.norm(per_link[:, :3], axis=1) > 1.0) == 2
        assert reading.internal_contact_geom_pairs == (("contact_tip", "other_tip"),)
        assert reading.valid_for_admittance
        assert reading.force_world_n == pytest.approx((0.0, 0.0, 0.0), abs=1e-5)
        assert reading.torque_flange_world_nm == pytest.approx(
            (0.0, 0.0, 0.0), abs=1e-5
        )
    elif contact == "mixed":
        assert reading.internal_contact_geom_pairs == (("contact_tip", "other_tip"),)
        assert sensor.contacting_tool_geom_pairs(data) == (("ground_tip", "floor"),)
        assert reading.force_world_n[2] > 1.0
        assert not reading.valid_for_admittance
        with pytest.raises(ValueError, match="Mixed internal and external"):
            reading.tcp_wrench_sample(np.zeros(3), np.zeros(7), np.eye(3))
    else:
        assert reading.upstream_contact_geom_pairs == (("contact_tip", "arm"),)
        assert reading.force_world_n[0] < -1.0
        assert not reading.valid_for_admittance
        with pytest.raises(ValueError, match="upstream contact"):
            reading.tcp_wrench_sample(np.zeros(3), np.zeros(7), np.eye(3))


@pytest.mark.parametrize(
    "sample",
    [
        {"status": "unavailable"},
        {"status": "invalid"},
        {
            "status": "ok",
            "sim_time_s": 0.25,
            "frame": "tcp",
            "force_n": [1.0, 2.0, 3.0],
            "torque_nm": [4.0, 5.0, 6.0],
            "torque_may_have_residual": True,
        },
    ],
)
def test_observation_includes_public_cached_wrench_without_diagnostics(
    sample: dict[str, object], monkeypatch: pytest.MonkeyPatch
) -> None:
    env = object.__new__(URSwitchEnv)
    env._lock = RLock()
    env._episode_id = "contact-test"
    env._cameras = {}
    env._gripper_contact_point_tcp = np.zeros(3)
    env._contact_wrench_sample = sample.copy()
    monkeypatch.setattr(URSwitchEnv, "_robot_state", lambda self: {})
    monkeypatch.setattr(URSwitchEnv, "_task_status", lambda self: {})

    observation, _ = env._observation_pair()

    expected = dict(sample)
    expected.pop("torque_may_have_residual", None)
    assert observation["contact_wrench"] == expected


def test_tcp_translation_and_rotation_preserve_known_wrench() -> None:
    reading = ContactWrenchReading(
        sim_time_s=0.25,
        force_tcp_n=(0.0, 0.0, 0.0),
        torque_flange_tcp_nm=(0.0, 0.0, 0.0),
        force_world_n=(0.0, 10.0, 0.0),
        torque_flange_world_nm=(0.0, 0.0, 0.0),
        upstream_contact_geom_pairs=(),
        valid_for_admittance=True,
    )
    tcp_pose = np.asarray((0.0, 0.0, 0.2, 0.0, 0.0, 0.0, 1.0))
    base_rotation = np.asarray(((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
    sample = reading.tcp_wrench_sample(np.zeros(3), tcp_pose, base_rotation)
    assert sample.sim_time_s == 0.25
    assert sample.force_n == pytest.approx((10.0, 0.0, 0.0))
    assert sample.torque_nm == pytest.approx((0.0, -2.0, 0.0))
    assert sample.frame == "base"
    assert sample.gravity_compensated is True


def test_built_workcell_sensor_selects_only_fixture_subtree_and_unloaded_zero() -> None:
    model, data = build_workcell(actuation_mode="torque")
    model.options.timestep = 0.002
    sensor = ContactWrenchSensor(model)
    assert sensor.fixture_root.name == ("ur10e_gemini336_wrist_gemini336_wrist_fixture")
    names = {link.name for link in sensor.tool_links}
    assert any("camera_link" in name for name in names)
    assert any("robotiq_base_mount" in name for name in names)
    assert not any(name.startswith("ur3e_") for name in names)
    assert "ur10e_base" not in names
    sensor.enable_reports()
    mx.step(model, data)
    rotation = model.get_link_rotation_mats(data, indices=(sensor.flange.index,))[0]
    sample = sensor.sample(
        data,
        finished_step_time_s=0.002,
        active_tcp_rotation_world=rotation,
    )
    assert sample.force_world_n == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
    assert sample.torque_flange_world_nm == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
