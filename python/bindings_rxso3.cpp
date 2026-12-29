#include <pybind11/pybind11.h>
#include <pybind11/operators.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include "manif/RxSO3.h"

#include "bindings_checks.h"
#include "bindings_optional.h"
#include "bindings_lie_group_base.h"
#include "bindings_tangent_base.h"

namespace py = pybind11;

void wrap_RxSO3(py::module &m)
{
  using RxSO3d = manif::RxSO3d;
  using RxSO3Tangentd = manif::RxSO3Tangentd;
  using Scalar = RxSO3d::Scalar;
  using Quaternion = Eigen::Matrix<Scalar, 4, 1>;

  py::class_<manif::LieGroupBase<RxSO3d>, std::unique_ptr<manif::LieGroupBase<RxSO3d>, py::nodelete>> RxSO3_base(m, "_RxSO3Base");
  py::class_<manif::TangentBase<RxSO3Tangentd>, std::unique_ptr<manif::TangentBase<RxSO3Tangentd>, py::nodelete>> RxSO3_tan_base(m, "_RxSO3TangentBase");

  py::class_<RxSO3d, manif::LieGroupBase<RxSO3d>> RxSO3(m, "RxSO3");
  py::class_<RxSO3Tangentd, manif::TangentBase<RxSO3Tangentd>> RxSO3_tan(m, "RxSO3Tangent");

  // group

  wrap_lie_group_base<RxSO3d, manif::LieGroupBase<RxSO3d>>(
      RxSO3,
      [](const RxSO3d::DataType& data) {
        check_quaternion(data.head<4>());
        check_scale(data(4));
      });

  RxSO3.def(py::init([](const Scalar roll, const Scalar pitch, const Scalar yaw,
                        const Scalar scale) {
                       check_scale(scale);
                       return RxSO3d(roll, pitch, yaw, scale);
                   }),
            py::arg("roll"), py::arg("pitch"), py::arg("yaw"), py::arg("scale"));
  RxSO3.def(py::init([](const Scalar x, const Scalar y, const Scalar z, const Scalar w,
                        const Scalar scale) {
                       check_quaternion(Quaternion(x, y, z, w));
                       check_scale(scale);
                       return RxSO3d(x, y, z, w, scale);
                   }),
            py::arg("x"), py::arg("y"), py::arg("z"), py::arg("w"), py::arg("scale"));
  RxSO3.def(py::init([](const Quaternion& quat, const Scalar scale) {
                       check_quaternion(quat);
                       check_scale(scale);
                       return RxSO3d(Eigen::Quaternion<Scalar>(quat), scale);
                   }),
            py::arg("quaternion"), py::arg("scale"));

  RxSO3.def("transform", &RxSO3d::transform);
  RxSO3.def("rotation", &RxSO3d::rotation);
  RxSO3.def("scale", &RxSO3d::scale);
  RxSO3.def("x", &RxSO3d::x);
  RxSO3.def("y", &RxSO3d::y);
  RxSO3.def("z", &RxSO3d::z);
  RxSO3.def("w", &RxSO3d::w);
  RxSO3.def(
      "quat",
      [](const RxSO3d& rxso3) -> Quaternion { return rxso3.coeffs().head<4>(); });
  RxSO3.def(
      "quat",
      [](RxSO3d& rxso3, const Quaternion& quaternion) {
          check_quaternion(quaternion);
          rxso3.quat(quaternion);
      },
      py::arg("quaternion"));
  RxSO3.def("normalize", &RxSO3d::normalize);

  // tangent

  wrap_tangent_base<RxSO3Tangentd, manif::TangentBase<RxSO3Tangentd>>(RxSO3_tan);

  RxSO3_tan.def("x", &RxSO3Tangentd::x);
  RxSO3_tan.def("y", &RxSO3Tangentd::y);
  RxSO3_tan.def("z", &RxSO3Tangentd::z);
  RxSO3_tan.def("s", &RxSO3Tangentd::s);
}
