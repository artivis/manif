#include <pybind11/pybind11.h>
#include <pybind11/operators.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include "manif/RxSO3.h"
#include "manif/Sim3.h"

#include "bindings_checks.h"
#include "bindings_optional.h"
#include "bindings_lie_group_base.h"
#include "bindings_tangent_base.h"

namespace py = pybind11;

void wrap_Sim3(py::module &m)
{
  using Sim3d = manif::Sim3d;
  using Sim3Tangentd = manif::Sim3Tangentd;
  using Scalar = Sim3d::Scalar;
  using Translation = Sim3d::Translation;
  using Quaternion = Eigen::Matrix<Scalar, 4, 1>;

  py::class_<manif::LieGroupBase<Sim3d>, std::unique_ptr<manif::LieGroupBase<Sim3d>, py::nodelete>> Sim3_base(m, "_Sim3Base");
  py::class_<manif::TangentBase<Sim3Tangentd>, std::unique_ptr<manif::TangentBase<Sim3Tangentd>, py::nodelete>> Sim3_tan_base(m, "_Sim3TangentBase");

  py::class_<Sim3d, manif::LieGroupBase<Sim3d>> Sim3(m, "Sim3");
  py::class_<Sim3Tangentd, manif::TangentBase<Sim3Tangentd>> Sim3_tan(m, "Sim3Tangent");

  // group

  wrap_lie_group_base<Sim3d, manif::LieGroupBase<Sim3d>>(
      Sim3,
      [](const Sim3d::DataType& data) {
        check_quaternion(data.segment<4>(3));
        check_scale(data(7));
      });

  Sim3.def(py::init([](const Scalar x, const Scalar y, const Scalar z,
                       const Scalar roll, const Scalar pitch, const Scalar yaw,
                       const Scalar scale) {
                       check_scale(scale);
                       return Sim3d(x, y, z, roll, pitch, yaw, scale);
                   }),
           py::arg("x"), py::arg("y"), py::arg("z"),
           py::arg("roll"), py::arg("pitch"), py::arg("yaw"),
           py::arg("scale"));
  Sim3.def(py::init([](const Translation& pos, const Quaternion& quat, const Scalar scale) {
                       check_quaternion(quat);
                       check_scale(scale);
                       return Sim3d(pos, Eigen::Quaternion<Scalar>(quat), scale);
                   }),
           py::arg("position"), py::arg("quaternion"), py::arg("scale"));
  Sim3.def(py::init<const Translation&, const manif::RxSO3d&>(),
           py::arg("translation"), py::arg("rxso3"));

  Sim3.def("transform", &Sim3d::transform);
  Sim3.def("rotation", &Sim3d::rotation);

  Sim3.def(
      "translation",
      static_cast<Sim3d::Translation (Sim3d::*)(void) const>(&Sim3d::translation));
  Sim3.def(
      "translation",
      static_cast<void (Sim3d::*)(const Sim3d::Translation&)>(&Sim3d::translation),
      py::arg("translation"));

  Sim3.def(
      "scale",
      static_cast<Sim3d::Scale (Sim3d::*)(void) const>(&Sim3d::scale));
  Sim3.def(
      "scale",
      [](Sim3d& sim3, const Scalar scale) {
          check_scale(scale);
          sim3.scale(scale);
      },
      py::arg("scale"));

  Sim3.def(
      "quat",
      [](const Sim3d& sim3) -> Quaternion { return sim3.coeffs().segment<4>(3); });
  Sim3.def(
      "quat",
      [](Sim3d& sim3, const Quaternion& quaternion) {
          check_quaternion(quaternion);
          sim3.quat(quaternion);
      },
      py::arg("quaternion"));

  Sim3.def("x", &Sim3d::x);
  Sim3.def("y", &Sim3d::y);
  Sim3.def("z", &Sim3d::z);
  Sim3.def("normalize", &Sim3d::normalize);

  // tangent

  wrap_tangent_base<Sim3Tangentd, manif::TangentBase<Sim3Tangentd>>(Sim3_tan);

  Sim3_tan.def("lin", [](const Sim3Tangentd& t) -> Translation { return t.lin(); });
  Sim3_tan.def("ang", [](const Sim3Tangentd& t) -> Eigen::Matrix<Scalar, 3, 1> { return t.ang(); });
  Sim3_tan.def("sca", [](const Sim3Tangentd& t) -> Scalar { return t.sca()(0); });
}
