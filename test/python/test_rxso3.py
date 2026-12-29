import numpy as np
import pytest

from manifpy import RxSO3, RxSO3Tangent


def test_constructor():
    state = RxSO3(0, 0, 0, 1, 2)
    assert 0 == state.x()
    assert 0 == state.y()
    assert 0 == state.z()
    assert 1 == state.w()
    assert 2 == state.scale()

    state = RxSO3(0, 0, 0, 3)
    assert ([0, 0, 0, 1] == state.quat()).all()
    assert 3 == state.scale()

    state = RxSO3(quaternion=np.array([0, 0, 0, 1]), scale=4)
    assert ([0, 0, 0, 1] == state.quat()).all()
    assert 4 == state.scale()

    with pytest.raises(ValueError):
        RxSO3(quaternion=np.array([1, 0, 0, 1]), scale=1)

    with pytest.raises(ValueError):
        RxSO3(quaternion=np.array([0, 0, 0, 1]), scale=-1)

    with pytest.raises(ValueError):
        RxSO3(1, 0, 0, 1, 1)

    with pytest.raises(ValueError):
        RxSO3(0, 0, 0, 1, 0)

    with pytest.raises(ValueError):
        RxSO3(0, 0, 0, -1)

def test_data_constructor():
    assert 2 == RxSO3(np.array([0, 0, 0, 1, 2])).scale()

    for data in ([1, 0, 0, 1, 2], [0, 0, 0, 1, -1]):
        with pytest.raises(ValueError):
            RxSO3(np.array(data))

def test_accessors():
    state = RxSO3.Identity()

    assert 0 == state.x()
    assert 0 == state.y()
    assert 0 == state.z()
    assert 1 == state.w()
    assert 1 == state.scale()
    assert ([0, 0, 0, 1] == state.quat()).all()

    state.quat([0, 1, 0, 0])
    assert ([0, 1, 0, 0] == state.quat()).all()
    assert 1 == state.scale()

    with pytest.raises(ValueError):
        state.quat([0, 1, 0, 1])

    delta = RxSO3Tangent.Zero()

    assert 0 == delta.x()
    assert 0 == delta.y()
    assert 0 == delta.z()
    assert 0 == delta.s()

def test_transform():
    state = RxSO3.Identity()
    transform = state.transform()

    assert (4, 4) == transform.shape
    assert (np.identity(4) == transform).all()

    state = RxSO3(0, 0, 0, 2)
    expected = np.identity(4)
    expected[:3, :3] *= 2
    assert (expected == state.transform()).all()

def test_rotation():
    state = RxSO3.Identity()
    rotation = state.rotation()

    assert (3, 3) == rotation.shape
    assert (np.identity(3) == rotation).all()

def test_scale_exp_log():
    delta = RxSO3Tangent(np.array([0.1, 0.2, 0.3, 0.7]))
    state = delta.exp()

    assert np.exp(0.7) == pytest.approx(state.scale())
    assert state.log() == delta

def test_normalize():
    state = RxSO3.Random()
    state.normalize()
    assert 1 == pytest.approx(np.linalg.norm(state.quat()))
