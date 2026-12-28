#include <pybind11/pybind11.h>
#include <pybind11/operators.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include "manif/DHu.h"

#include "bindings_optional.h"
#include "bindings_lie_group_base.h"
#include "bindings_tangent_base.h"

namespace py = pybind11;

void wrap_DHu(py::module &m)
{
  using DHud = manif::DHud;
  using DHuTangentd = manif::DHuTangentd;
  using Scalar = DHud::Scalar;
  using Translation = DHud::Translation;
  using Quaternion = Eigen::Matrix<Scalar, 4, 1>;

  py::class_<manif::LieGroupBase<DHud>, std::unique_ptr<manif::LieGroupBase<DHud>, py::nodelete>> DHu_base(m, "_DHuBase");
  py::class_<manif::TangentBase<DHuTangentd>, std::unique_ptr<manif::TangentBase<DHuTangentd>, py::nodelete>> DHu_tan_base(m, "_DHuTangentBase");

  py::class_<DHud, manif::LieGroupBase<DHud>> DHu(m, "DHu");
  py::class_<DHuTangentd, manif::TangentBase<DHuTangentd>> DHu_tan(m, "DHuTangent");

  // group

  wrap_lie_group_base<DHud, manif::LieGroupBase<DHud>>(DHu);

  DHu.def(py::init<const Scalar, const Scalar, const Scalar,
                   const Scalar, const Scalar, const Scalar>(),
          py::arg("x"), py::arg("y"), py::arg("z"),
          py::arg("roll"), py::arg("pitch"), py::arg("yaw"));
  DHu.def(py::init([](const Translation& pos, const Quaternion& quat) {
                       if (abs(quat.norm() - Scalar(1)) >= manif::Constants<Scalar>::eps) {
                           throw pybind11::value_error("The quaternion is not normalized!");
                       }
                       return DHud(pos, Eigen::Quaternion<Scalar>(quat));
                   }),
          py::arg("position"), py::arg("quaternion"));
  DHu.def(py::init([](const Quaternion& real, const Quaternion& dual) {
                       if (abs(real.norm() - Scalar(1)) >= manif::Constants<Scalar>::eps) {
                           throw pybind11::value_error("The real part is not normalized!");
                       }
                       if (abs(real.dot(dual)) >= manif::Constants<Scalar>::eps * std::max(Scalar(1), dual.norm())) {
                           throw pybind11::value_error("The dual part is not orthogonal to the real part!");
                       }
                       return DHud(Eigen::Quaternion<Scalar>(real), Eigen::Quaternion<Scalar>(dual));
                   }),
          py::arg("real"), py::arg("dual"));

  DHu.def("transform", &DHud::transform);
  DHu.def("rotation", &DHud::rotation);

  DHu.def(
      "translation",
      static_cast<Translation (DHud::*)(void) const>(&DHud::translation));
  DHu.def(
      "translation",
      static_cast<void (DHud::*)(const Translation&)>(&DHud::translation),
      py::arg("translation"));

  DHu.def(
      "real",
      [](const DHud& dhu) -> Quaternion { return dhu.coeffs().segment<4>(0); });
  DHu.def(
      "dual",
      [](const DHud& dhu) -> Quaternion { return dhu.coeffs().segment<4>(4); });

  DHu.def(
      "quat",
      [](const DHud& dhu) -> Quaternion { return dhu.coeffs().segment<4>(0); });
  DHu.def(
      "quat",
      [](DHud& dhu, const Quaternion& quaternion) {
          if (abs(quaternion.norm() - Scalar(1)) >= manif::Constants<Scalar>::eps) {
              throw pybind11::value_error("The quaternion is not normalized!");
          }
          dhu.quat(quaternion);
      },
      py::arg("quaternion"));

  DHu.def("conjugate", &DHud::conjugate);
  DHu.def("conjugatedual", &DHud::conjugatedual);

  DHu.def("x", &DHud::x);
  DHu.def("y", &DHud::y);
  DHu.def("z", &DHud::z);
  DHu.def("normalize", &DHud::normalize);

  // tangent

  wrap_tangent_base<DHuTangentd, manif::TangentBase<DHuTangentd>>(DHu_tan);

  DHu_tan.def("lin", [](const DHuTangentd& t) -> Translation { return t.lin(); });
  DHu_tan.def("ang", [](const DHuTangentd& t) -> Eigen::Matrix<Scalar, 3, 1> { return t.ang(); });
}
