"""Installation smoke test — no hardware required.

Run with:
    python test_install.py
"""

def test_import():
    from lerobot_robot_tm12 import TM12Robot, TM12RobotConfig, compute_book_grip
    print("[OK] import")
    return TM12Robot, TM12RobotConfig, compute_book_grip


def test_lerobot_discovery():
    """LeRobot should be able to find the 'tm12' type via its plugin system."""
    from lerobot.robots import RobotConfig
    cfg = RobotConfig.get_choice_class("tm12")
    assert cfg.__name__ == "TM12RobotConfig"
    print("[OK] LeRobot plugin discovery — type='tm12' found")


def test_config():
    from lerobot_robot_tm12 import TM12RobotConfig
    cfg = TM12RobotConfig(robot_ip="192.168.1.33", gripper_port="/dev/ttyUSB0")
    assert cfg.robot_ip == "192.168.1.33"
    assert cfg.speed == 0.10
    assert cfg.accel_duration == 200
    assert cfg.gripper_port == "/dev/ttyUSB0"
    print(f"[OK] TM12RobotConfig  ip={cfg.robot_ip}  speed={cfg.speed}  gripper={cfg.gripper_port}")


def test_features():
    """observation_features and action_features must be callable without hardware."""
    from lerobot_robot_tm12 import TM12Robot, TM12RobotConfig
    cfg = TM12RobotConfig(robot_ip="192.168.1.33", gripper_port="/dev/ttyUSB0")
    robot = TM12Robot(cfg)

    obs = robot.observation_features
    act = robot.action_features

    # 6 joints + gripper
    assert "joint_1.pos" in obs and "joint_6.pos" in obs
    assert "gripper.gap" in obs
    assert "joint_1.pos" in act and "joint_6.pos" in act
    assert "gripper.gap" in act

    print(f"[OK] observation_features: {list(obs.keys())}")
    print(f"[OK] action_features:      {list(act.keys())}")


def test_gripper_math():
    from lerobot_robot_tm12 import compute_book_grip
    from lerobot_robot_tm12.gripper import (
        GAP_MAX, GAP_MIN,
        angle_from_gap, gap_from_angle,
        auto_force_from_thickness,
    )

    # Round-trip: gap -> angle -> gap  (should be ~identical)
    for gap in [5.0, 10.0, 20.0, 30.0]:
        angle = angle_from_gap(gap)
        recovered = gap_from_angle(angle)
        assert abs(recovered - gap) < 0.01, f"Round-trip failed at gap={gap}"
    print("[OK] gap ↔ angle round-trip")

    # Auto-force clamp
    f_thin = auto_force_from_thickness(1.0)    # very thin book
    f_thick = auto_force_from_thickness(100.0)  # very thick book
    assert f_thin == 150.0,  f"Expected min clamp 150g, got {f_thin}"
    assert f_thick == 1800.0, f"Expected max clamp 1800g, got {f_thick}"
    print(f"[OK] auto_force clamp  min={f_thin}g  max={f_thick}g")

    # Two-stage grip plan for a 25 mm book
    plan = compute_book_grip(25.0)
    assert plan["stage1_gap"] <= GAP_MAX
    assert plan["stage2_gap"] >= GAP_MIN
    assert plan["stage2_gap"] <= plan["stage1_gap"], "Stage2 should be tighter than Stage1"
    print(f"[OK] compute_book_grip(25mm)")
    print(f"     stage1  gap={plan['stage1_gap']:.2f}mm  angle={plan['stage1_angle']:.2f}°")
    print(f"     stage2  gap={plan['stage2_gap']:.2f}mm  angle={plan['stage2_angle']:.2f}°")
    print(f"     force   target={plan['target_force']:.1f}g  real={plan['real_force']:.1f}g")
    print(f"     overtravel={plan['overtravel']:.3f}mm")


if __name__ == "__main__":
    print("=" * 55)
    print("  lerobot_robot_tm12  installation smoke test")
    print("=" * 55)

    test_import()
    test_lerobot_discovery()
    test_config()
    test_features()
    test_gripper_math()

    print()
    print("All tests passed. Hardware not required for this test.")
    print("Next steps:")
    print("  1. Flash Arduino with updated firmware (G <gap_mm> command)")
    print("  2. Run TMflow Listen Node project on TM12")
    print("  3. lerobot-teleoperate --robot.type=tm12 --robot.robot_ip=192.168.1.33")
