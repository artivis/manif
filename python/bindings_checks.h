#ifndef _MANIF_PYTHON_BINDINGS_CHECKS_H_
#define _MANIF_PYTHON_BINDINGS_CHECKS_H_

#include <pybind11/pybind11.h>

#include <Eigen/Core>

#include <cmath>

#include "manif/constants.h"

// MANIF_ASSERT is compiled out in release builds,
// so user inputs must be validated explicitly to raise in Python.
// Comparisons are written so that NaN is rejected.

template <typename Derived>
void check_quaternion(const Eigen::MatrixBase<Derived>& quaternion)
{
  using Scalar = typename Derived::Scalar;
  using std::abs;
  if (!(abs(quaternion.norm() - Scalar(1)) < manif::Constants<Scalar>::eps)) {
    throw pybind11::value_error("The quaternion is not normalized!");
  }
}

template <typename Scalar>
void check_scale(const Scalar scale)
{
  if (!(scale > Scalar(0))) {
    throw pybind11::value_error("The scale must be strictly positive!");
  }
}

template <typename Scalar>
void check_complex(const Scalar real, const Scalar imag)
{
  using std::abs;
  if (!(abs(std::hypot(real, imag) - Scalar(1)) < manif::Constants<Scalar>::eps)) {
    throw pybind11::value_error("The complex number is not normalized!");
  }
}

#endif // _MANIF_PYTHON_BINDINGS_CHECKS_H_
