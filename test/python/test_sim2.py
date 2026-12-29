import numpy as np
import pytest

from manifpy import RxSO2, Sim2, Sim2Tangent


def test_constructor():
    state = Sim2(4, 2, 1, 0, 3)
    assert 4 == state.x()
    assert 2 == state.y()
    assert 1 == state.real()
    assert 0 == state.imag()
    assert 0 == state.angle()
    assert 3 == state.scale()

    state = Sim2(2, 4, 0.17, 2)
    assert 2 == state.x()
    assert 4 == state.y()
    assert 0.17 == pytest.approx(state.angle())
    assert 2 == state.scale()

    state = Sim2(np.array([2, 4]), 1+0j, 2)
    assert 2 == state.x()
    assert 4 == state.y()
    assert 0 == state.angle()
    assert 2 == state.scale()

    state = Sim2(np.array([2, 4]), RxSO2(0.17, 2))
    assert 2 == state.x()
    assert 4 == state.y()
    assert 0.17 == pytest.approx(state.angle())
    assert 2 == state.scale()

    with pytest.raises(ValueError):
        Sim2(4, 2, 0.17, 0)

    with pytest.raises(ValueError):
        Sim2(4, 2, 1, 1, 1)

    with pytest.raises(ValueError):
        Sim2(4, 2, 1, 0, -1)

    with pytest.raises(ValueError):
        Sim2(np.array([2, 4]), 1+1j, 1)

    with pytest.raises(ValueError):
        Sim2(np.array([2, 4]), 1+0j, -1)

    delta = Sim2Tangent(4, 2, 0.17, 0.5)
    assert 4 == delta.x()
    assert 2 == delta.y()
    assert 0.17 == delta.angle()
    assert 0.5 == delta.sigma()

def test_data_constructor():
    assert 2 == Sim2(np.array([4, 2, 1, 0, 2])).scale()

    for data in ([4, 2, 1, 1, 2], [4, 2, 1, 0, -1]):
        with pytest.raises(ValueError):
            Sim2(np.array(data))

def test_accessors():
    state = Sim2.Identity()

    assert 0 == state.x()
    assert 0 == state.y()
    assert 1 == state.real()
    assert 0 == state.imag()
    assert 0 == state.angle()
    assert 1 == state.scale()

    state.translation([1, 2])
    assert ([1, 2] == state.translation()).all()

    state.scale(3)
    assert 3 == state.scale()

    with pytest.raises(ValueError):
        state.scale(-1)

    delta = Sim2Tangent.Zero()

    assert 0 == delta.x()
    assert 0 == delta.y()
    assert 0 == delta.angle()
    assert 0 == delta.sigma()

def test_transform():
    state = Sim2.Identity()
    transform = state.transform()

    assert (3, 3) == transform.shape
    assert (np.identity(3) == transform).all()

    state = Sim2(1, 2, 0, 3)
    expected = np.array([[3, 0, 1], [0, 3, 2], [0, 0, 1]])
    assert (expected == state.transform()).all()

def test_rotation():
    state = Sim2.Identity()
    rotation = state.rotation()

    assert (2, 2) == rotation.shape
    assert (np.identity(2) == rotation).all()

def test_translation():
    state = Sim2.Identity()
    translation = state.translation()

    assert (2,) == translation.shape
    assert (np.zeros(2,) == translation).all()

def test_act():
    state = Sim2(1, 2, 0, 3)
    point = np.array([1, 1])

    assert ([4, 5] == state.act(point)).all()

    J_self = np.zeros((2, 4))
    J_p = np.zeros((2, 2))
    state.act(point, J_self, J_p)

    assert 3 * np.identity(2) == pytest.approx(J_p)
    assert 3 * np.identity(2) == pytest.approx(J_self[:, :2])
    assert [3, 3] == pytest.approx(J_self[:, 3])
