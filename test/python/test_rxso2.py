import numpy as np
import pytest

from manifpy import RxSO2, RxSO2Tangent


def test_constructor():
    state = RxSO2(0.17, 2)
    assert 0.17 == pytest.approx(state.angle())
    assert 2 == state.scale()

    state = RxSO2(1, 0, 3)
    assert 1 == state.real()
    assert 0 == state.imag()
    assert 0 == state.angle()
    assert 3 == state.scale()

    delta = RxSO2Tangent(0.17, 0.5)
    assert 0.17 == delta.angle()
    assert 0.5 == delta.sigma()

    with pytest.raises(ValueError):
        RxSO2(1, 1, 1)

    with pytest.raises(ValueError):
        RxSO2(1, 0, 0)

    with pytest.raises(ValueError):
        RxSO2(0.17, -1)

def test_data_constructor():
    assert 2 == RxSO2(np.array([1, 0, 2])).scale()

    for data in ([1, 1, 2], [1, 0, -1], [np.nan, 0, 1]):
        with pytest.raises(ValueError):
            RxSO2(np.array(data))

def test_accessors():
    state = RxSO2.Identity()

    assert 1 == state.real()
    assert 0 == state.imag()
    assert 0 == state.angle()
    assert 1 == state.scale()

    delta = RxSO2Tangent.Zero()

    assert 0 == delta.angle()
    assert 0 == delta.sigma()

def test_transform():
    state = RxSO2.Identity()
    transform = state.transform()

    assert (3, 3) == transform.shape
    assert (np.identity(3) == transform).all()

    state = RxSO2(0, 2)
    expected = np.identity(3)
    expected[:2, :2] = 2 * state.rotation()
    assert (expected == state.transform()).all()

def test_rotation():
    state = RxSO2.Identity()
    rotation = state.rotation()

    assert (2, 2) == rotation.shape
    assert (np.identity(2) == rotation).all()

def test_scale_exp_log():
    delta = RxSO2Tangent(0.3, 0.7)
    state = delta.exp()

    assert 0.3 == pytest.approx(state.angle())
    assert np.exp(0.7) == pytest.approx(state.scale())
    assert state.log() == delta

def test_normalize():
    state = RxSO2.Random()
    state.normalize()
    assert 1 == pytest.approx(state.real()**2 + state.imag()**2)
