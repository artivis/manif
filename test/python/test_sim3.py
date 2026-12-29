import numpy as np
import pytest

from manifpy import RxSO3, Sim3, Sim3Tangent


def test_constructor():
    state = Sim3(0, 0, 0, 0, 0, 0, 1)
    assert 0 == state.x()
    assert 0 == state.y()
    assert 0 == state.z()
    assert ([0, 0, 0, 1] == state.quat()).all()
    assert 1 == state.scale()

    state = Sim3(position=np.array([1, 2, 3]), quaternion=np.array([0, 0, 0, 1]), scale=2)
    assert 1 == state.x()
    assert 2 == state.y()
    assert 3 == state.z()
    assert ([0, 0, 0, 1] == state.quat()).all()
    assert 2 == state.scale()

    with pytest.raises(ValueError):
        Sim3(position=np.array([1, 2, 3]), quaternion=np.array([1, 0, 0, 1]), scale=2)

    with pytest.raises(ValueError):
        Sim3(position=np.array([1, 2, 3]), quaternion=np.array([0, 0, 0, 1]), scale=0)

    with pytest.raises(ValueError):
        Sim3(0, 0, 0, 0, 0, 0, -1)

    state = Sim3(np.array([1, 2, 3]), RxSO3(0, 0, 0, 2))
    assert ([1, 2, 3] == state.translation()).all()
    assert 2 == state.scale()

def test_data_constructor():
    assert 2 == Sim3(np.array([1, 2, 3, 0, 0, 0, 1, 2])).scale()

    for data in ([1, 2, 3, 1, 0, 0, 1, 2], [1, 2, 3, 0, 0, 0, 1, -1]):
        with pytest.raises(ValueError):
            Sim3(np.array(data))

def test_accessors():
    state = Sim3.Identity()

    assert 0 == state.x()
    assert 0 == state.y()
    assert 0 == state.z()
    assert 1 == state.scale()

    assert (np.zeros(3) == state.translation()).all()
    assert ([0, 0, 0, 1] == state.quat()).all()

    state.translation([1, 2, 3])
    assert ([1, 2, 3] == state.translation()).all()

    state.quat([0, 1, 0, 0])
    assert ([0, 1, 0, 0] == state.quat()).all()
    # setting the quaternion must not alter the scale
    assert 1 == state.scale()

    with pytest.raises(ValueError):
        state.quat([0, 1, 0, 1])

    state.scale(3)
    assert 3 == state.scale()
    assert ([1, 2, 3] == state.translation()).all()

    with pytest.raises(ValueError):
        state.scale(-1)

    delta = Sim3Tangent.Zero()

    assert (np.zeros(3) == delta.lin()).all()
    assert (np.zeros(3) == delta.ang()).all()
    assert 0 == delta.sca()

def test_tangent_blocks():
    delta = Sim3Tangent(np.array([1, 2, 3, 4, 5, 6, 7]))

    assert ([1, 2, 3] == delta.lin()).all()
    assert ([4, 5, 6] == delta.ang()).all()
    assert 7 == delta.sca()

def test_transform():
    state = Sim3.Identity()
    transform = state.transform()

    assert (4, 4) == transform.shape
    assert (np.identity(4) == transform).all()

    state = Sim3(1, 2, 3, 0, 0, 0, 2)
    expected = np.identity(4)
    expected[:3, :3] *= 2
    expected[:3, 3] = [1, 2, 3]
    assert (expected == state.transform()).all()

def test_rotation():
    state = Sim3.Identity()
    rotation = state.rotation()

    assert (3, 3) == rotation.shape
    assert (np.identity(3) == rotation).all()

def test_act():
    state = Sim3(1, 2, 3, 0, 0, 0, 2)
    point = np.array([1, 1, 1])

    assert ([3, 4, 5] == state.act(point)).all()

    J_self = np.zeros((3, 7))
    J_p = np.zeros((3, 3))
    state.act(point, J_self, J_p)

    assert 2 * np.identity(3) == pytest.approx(J_p)
    assert 2 * np.identity(3) == pytest.approx(J_self[:, :3])
    assert [2, 2, 2] == pytest.approx(J_self[:, 6])
