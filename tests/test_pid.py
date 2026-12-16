
import pytest
from src.pid import PIDController


def test_pid_output():
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0, setpoint=10.0)

    output = pid.compute(measurement=5.0, dt=1.0)

    assert output == 10.0


def test_pid_integral():
    pid = PIDController(kp=0.0, ki=1.0, kd=0.0, setpoint=10.0)

    output = pid.compute(measurement=5.0, dt=1.0)

    assert output == 5.0


def test_pid_derivative():
    pid = PIDController(kp=0.0, ki=0.0, kd=1.0, setpoint=10.0)

    pid.compute(measurement=5.0, dt=1.0)
    output = pid.compute(measurement=7.0, dt=1.0)

    assert output == -2.0


def test_invalid_dt():
    pid = PIDController(kp=1.0, ki=1.0, kd=1.0)

    with pytest.raises(ValueError):
        pid.compute(measurement=5.0, dt=0)
def test_anti_windup():
    pid = PIDController(
        kp=1.0,
        ki=1.0,
        kd=0.0,
        setpoint=100.0,
        integral_limit=10.0
    )

    for _ in range(20):
        pid.compute(measurement=0.0, dt=1.0)

    assert pid.integral == 10.0