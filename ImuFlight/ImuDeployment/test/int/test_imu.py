import pytest

MANAGER = "ImuFlight.imuManager"
SIMULATOR = "ImuFlight.imuSimulator"
ESTIMATOR = "ImuFlight.attitudeEstimator"


def seconds_between(first, second):
    return second.get_time().get_float() - first.get_time().get_float()


def state(api, name):
    return api.get_event_pred(f"{MANAGER}.StateChanged", [name])


def fault(api, reason):
    return api.get_event_pred(f"{MANAGER}.SensorFault", [reason])


@pytest.fixture
def api(fprime_test_api):
    fprime_test_api.send_and_assert_command(f"{MANAGER}.STOP")
    fprime_test_api.send_and_assert_command(f"{SIMULATOR}.RESTORE")
    fprime_test_api.send_and_assert_command(f"{SIMULATOR}.SET_ROTATION", [0, 0, 0])
    fprime_test_api.send_and_assert_command(f"{SIMULATOR}.SET_ACCELERATION", [0, 0, 1])
    fprime_test_api.send_and_assert_command(f"{MANAGER}.GYRO_RANGE_PRM_SET", ["DEG_250"])
    fprime_test_api.send_and_assert_event(
        f"{MANAGER}.START", events=state(fprime_test_api, "RUNNING"), timeout=10
    )
    return fprime_test_api


def rotation_x(api):
    api.clear_histories()
    samples = api.assert_telemetry_sequence([f"{MANAGER}.Rotation"] * 2, timeout=5)
    return float(samples[1].get_val()["x"])


def test_measures_rotation(api):
    api.send_and_assert_command(f"{SIMULATOR}.SET_ROTATION", [10, 0, 0])
    assert rotation_x(api) == pytest.approx(10, abs=0.5)


def test_reads_ten_times_per_second(api):
    api.send_and_assert_command(f"{SIMULATOR}.SET_FAILURE_RATE", [100])
    failures = api.assert_event_sequence([f"{MANAGER}.ReadFailed"] * 5, timeout=3)
    period = seconds_between(failures[0], failures[4]) / 4
    print(f"\nRESULT Read period: {period * 1000:.0f} ms")
    assert period == pytest.approx(0.1, abs=0.01)


def test_recovers_from_dead_sensor(api):
    api.send_and_assert_command(f"{SIMULATOR}.SET_ROTATION", [10, 0, 0])
    broken, faulted = api.send_and_assert_event(
        f"{SIMULATOR}.SET_FAILURE_RATE",
        [100],
        events=[f"{SIMULATOR}.FailureRateSet", fault(api, "FAILED_IN_A_ROW")],
        timeout=5,
    )
    api.clear_histories()
    retries = api.assert_event_sequence([f"{MANAGER}.SetupFailed"] * 3, timeout=5)
    repaired, recovered = api.send_and_assert_event(
        f"{SIMULATOR}.RESTORE",
        events=[f"{SIMULATOR}.SensorRestored", f"{MANAGER}.SensorRecovered"],
        timeout=5,
    )
    print(f"\nRESULT Dead sensor detected in {seconds_between(broken, faulted):.2f} s")
    print(f"RESULT Retry period: {seconds_between(retries[0], retries[2]) / 2:.2f} s")
    print(f"RESULT Recovered in {seconds_between(repaired, recovered):.2f} s")
    assert seconds_between(broken, faulted) < 0.7
    assert seconds_between(retries[0], retries[2]) / 2 == pytest.approx(1.0, abs=0.05)
    assert seconds_between(repaired, recovered) < 1.3
    assert rotation_x(api) == pytest.approx(10, abs=0.5)


def test_range_change_keeps_rotation_correct(api):
    api.send_and_assert_command(f"{SIMULATOR}.SET_ROTATION", [400, 0, 0])
    api.send_and_assert_command(f"{MANAGER}.GYRO_RANGE_PRM_SET", ["DEG_500"])
    api.send_and_assert_command(f"{MANAGER}.STOP")
    api.send_and_assert_event(f"{MANAGER}.START", events=state(api, "RUNNING"), timeout=5)
    assert rotation_x(api) == pytest.approx(400, abs=0.5)

def test_detects_frozen_sensor(api):
    rotation_x(api)
    frozen, faulted = api.send_and_assert_event(
        f"{SIMULATOR}.FREEZE",
        [],
        events=[f"{SIMULATOR}.SensorFrozen", fault(api, "FROZEN")],
        timeout=5,
    )
    elapsed = seconds_between(frozen, faulted)
    print(f"RESULT frozen detection time: {elapsed:.3f} s")
    assert elapsed < 2

def test_detects_flaky_sensor(api):
    broken, faulted = api.send_and_assert_event(
        f"{SIMULATOR}.SET_FAILURE_RATE",
        [38],
        events=[f"{SIMULATOR}.FailureRateSet", fault(api, "TOO_MANY_FAILED")],
        timeout=10,
    )
    elapsed = seconds_between(broken, faulted)
    print(f"RESULT flaky detection time: {elapsed:.3f} s")
    assert elapsed < 5


def test_estimates_roll(api):
    api.send_and_assert_command(f"{MANAGER}.STOP")
    api.send_and_assert_command(f"{SIMULATOR}.SET_ACCELERATION", [0, 0.5, 0.866])
    api.send_and_assert_event(f"{MANAGER}.START", events=state(api, "RUNNING"), timeout=5)
    api.clear_histories()
    samples = api.assert_telemetry_sequence([f"{ESTIMATOR}.Roll"] * 2, timeout=5)
    assert float(samples[1].get_val()) == pytest.approx(30, abs=1)    
   
