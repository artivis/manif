import numpy as np
import pytest

from manifpy import DHu, DHuTangent, SE3


def test_constructor():
    state = DHu(0, 0, 0, 0, 0, 0)
    assert 0 == state.x()
    assert 0 == state.y()
    assert 0 == state.z()
    assert ([0, 0, 0, 1] == state.quat()).all()
    assert ([0, 0, 0, 1] == state.real()).all()
    assert ([0, 0, 0, 0] == state.dual()).all()

    state = DHu(position=np.array([1, 2, 3]), quaternion=np.array([0, 0, 0, 1]))
    assert 1 == state.x()
    assert 2 == state.y()
    assert 3 == state.z()
    assert ([0, 0, 0, 1] == state.real()).all()
    # dual = 1/2 t q
    assert ([0.5, 1, 1.5, 0] == state.dual()).all()

    with pytest.raises(ValueError):
        DHu(position=np.array([1, 2, 3]), quaternion=np.array([1, 0, 0, 1]))

    state = DHu(real=np.array([0, 0, 0, 1]), dual=np.array([0.5, 1, 1.5, 0]))
    assert np.allclose([1, 2, 3], state.translation())

    # real part not normalized
    with pytest.raises(ValueError):
        DHu(real=np.array([1, 0, 0, 1]), dual=np.zeros(4))

    # dual part not orthogonal to the real part
    with pytest.raises(ValueError):
        DHu(real=np.array([0, 0, 0, 1]), dual=np.array([0, 0, 0, 1]))


def test_data_constructor():
    state = DHu(np.array([0, 0, 0, 1, 0.5, 1, 1.5, 0]))
    assert np.allclose([1, 2, 3], state.translation())

    for data in ([1, 0, 0, 1, 0, 0, 0, 0], [0, 0, 0, 1, 0, 0, 0, 1]):
        with pytest.raises(ValueError):
            DHu(np.array(data))


def test_accessors():
    state = DHu.Identity()

    assert 0 == state.x()
    assert 0 == state.y()
    assert 0 == state.z()

    assert (np.zeros(3) == state.translation()).all()
    assert ([0, 0, 0, 1] == state.quat()).all()

    state.translation([1, 2, 3])
    assert np.allclose([1, 2, 3], state.translation())

    state.quat([0, 1, 0, 0])
    assert ([0, 1, 0, 0] == state.quat()).all()
    # setting the quaternion must not alter the translation
    assert np.allclose([1, 2, 3], state.translation())

    with pytest.raises(ValueError):
        state.quat([0, 1, 0, 1])

    delta = DHuTangent.Zero()

    assert (np.zeros(3) == delta.lin()).all()
    assert (np.zeros(3) == delta.ang()).all()


def test_transform():
    state = DHu.Identity()
    transform = state.transform()

    assert (4, 4) == transform.shape
    assert (np.identity(4) == transform).all()

    state = DHu(1, 2, 3, 0.1, 0.2, 0.3)
    expected = SE3(1, 2, 3, 0.1, 0.2, 0.3).transform()
    assert np.allclose(expected, state.transform())


def test_rotation():
    state = DHu.Identity()
    rotation = state.rotation()

    assert (3, 3) == rotation.shape
    assert (np.identity(3) == rotation).all()


def test_conjugate():
    state = DHu.Random()

    assert np.allclose(state.inverse().coeffs(), state.conjugate().coeffs())
    assert np.allclose(state.real(), state.conjugatedual().real())
    assert np.allclose(-state.dual(), state.conjugatedual().dual())


def test_composition_matches_se3():
    a = DHu(1, 2, 3, 0.1, 0.2, 0.3)
    b = DHu(-1, 0.5, 2, 0.3, -0.2, 0.1)

    sa = SE3(1, 2, 3, 0.1, 0.2, 0.3)
    sb = SE3(-1, 0.5, 2, 0.3, -0.2, 0.1)

    assert np.allclose((sa * sb).transform(), (a * b).transform())
    assert np.allclose(sa.log().coeffs(), a.log().coeffs())


def test_normalize():
    state = DHu.Identity()
    state.normalize()
    assert ([0, 0, 0, 1, 0, 0, 0, 0] == state.coeffs()).all()
