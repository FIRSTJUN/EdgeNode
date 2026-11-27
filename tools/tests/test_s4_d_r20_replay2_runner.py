import hashlib
from pathlib import Path
import runpy


WORKSPACE = Path("/workspace")
R20 = WORKSPACE / (
    "local_data/s4_d_fixed_sensor_20261120/"
    "d100_shared_endpoint_motion_20261123_r31/verification_20261124/"
    "failure_cause_continuation_20261124/bounded_past_pose_r20_20261124")
RUNNER = R20 / "run-positive-case2-r20-replay2.py"
PRESERVED = R20 / "run-positive-case2-r20.py"


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def transformed():
    replay2 = runpy.run_path(str(RUNNER), run_name="replay2_unit")
    base = runpy.run_path(str(PRESERVED), run_name="replay1_unit")
    return replay2, replay2["replay2_source"](base)


def test_preserved_replay1_and_failure_evidence_are_immutable():
    replay2, _ = transformed()
    assert sha256(PRESERVED) == replay2["EXPECTED_BASE"]
    receipt = replay2["validate_replay1_failure"]()
    assert receipt["child_exit"] == 1
    assert receipt["storage_abort"] is False
    assert receipt["trial_output_created"] is False
    assert receipt["positive_motion_possible_before_rejection"] is False


def test_replay2_uses_only_new_output_names_and_compiles():
    replay2, source = transformed()
    assert "positive_case2_r20_20261124" not in source
    assert "random_route_2026112206_02_r20_replay1" not in source
    assert "d100-r20-case2-replay1" not in source
    assert "positive_case2_r20_replay2_20261124" in source
    assert "random_route_2026112206_02_r20_replay2" in source
    assert "d100-r20-case2-replay2" in source
    assert not replay2["REPLAY2"].exists()
    compile(source, str(PRESERVED), "exec")


def test_child_exit_is_sealed_before_summary_parsing():
    _, source = transformed()
    seal = source.index('trial_exit_receipt_path = RUN_ROOT /')
    write = source.index('with trial_exit_receipt_path.open("x")', seal)
    parse = source.index("summary = load(summary_path)", write)
    qualification = source.index("qualified = bool(", parse)
    assert seal < write < parse < qualification
    assert '"summary_present": summary_path.is_file()' in source
    assert '"summary_parse_error": summary_parse_error' in source


def test_malformed_prearm_actor_and_stop_receipt_are_fail_closed():
    _, source = transformed()
    assert "and speed_mps(prearm_actual)" not in source
    assert "audit_actor_speed_mps(prearm_actual)" in source
    assert "actual_ack_stop = dictionary_or_empty" in source
    assert 'actual_ack_stop.get("success") is True' in source
    assert 'actual_ack_stop.get("emergency_brake_requested") is False' in source
