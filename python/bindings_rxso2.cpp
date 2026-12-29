#include <pybind11/pybind11.h>
#include <pybind11/operators.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>

#include "manif/RxSO2.h"

#include "bindings_checks.h"
#include "bindings_optional.h"
#include "bindings_lie_group_base.h"
#include "bindings_tangent_base.h"

namespace py = pybind11;

void wrap_RxSO2(py::module &m)
{
  using RxSO2d = manif::RxSO2d;
  using RxSO2Tangentd = manif::RxSO2Tangentd;
  using Scalar = RxSO2d::Scalar;

  py::class_<manif::LieGroupBase<RxSO2d>, std::unique_ptr<manif::LieGroupBase<RxSO2d>, py::nodelete>> RxSO2_base(m, "_RxSO2Base");
  py::class_<manif::TangentBase<RxSO2Tangentd>, std::unique_ptr<manif::TangentBase<RxSO2Tangentd>, py::nodelete>> RxSO2_tan_base(m, "_RxSO2TangentBase");

  py::class_<RxSO2d, manif::LieGroupBase<RxSO2d>> RxSO2(m, "RxSO2");
  py::class_<RxSO2Tangentd, manif::TangentBase<RxSO2Tangentd>> RxSO2_tan(m, "RxSO2Tangent");

  // group

  wrap_lie_group_base<RxSO2d, manif::LieGroupBase<RxSO2d>>(
      RxSO2,
      [](const RxSO2d::DataType& data) {
        check_complex(data(0), data(1));
        check_scale(data(2));
      });

  RxSO2.def(py::init([](const Scalar theta, const Scalar scale) {
                       check_scale(scale);
                       return RxSO2d(theta, scale);
                   }),
            py::arg("theta"), py::arg("scale"));
  RxSO2.def(py::init([](const Scalar real, const Scalar imag, const Scalar scale) {
                       check_complex(real, imag);
                       check_scale(scale);
                       return RxSO2d(real, imag, scale);
                   }),
            py::arg("real"), py::arg("imag"), py::arg("scale"));

  RxSO2.def("transform", &RxSO2d::transform);
  RxSO2.def("rotation", &RxSO2d::rotation);
  RxSO2.def("real", &RxSO2d::real);
  RxSO2.def("imag", &RxSO2d::imag);
  RxSO2.def("angle", &RxSO2d::angle);
  RxSO2.def("scale", &RxSO2d::scale);
  RxSO2.def("normalize", &RxSO2d::normalize);

  // tangent

  wrap_tangent_base<RxSO2Tangentd, manif::TangentBase<RxSO2Tangentd>>(RxSO2_tan);

  RxSO2_tan.def(py::init<const Scalar, const Scalar>(),
                py::arg("theta"), py::arg("sigma"));
  RxSO2_tan.def("angle", &RxSO2Tangentd::angle);
  RxSO2_tan.def("sigma", &RxSO2Tangentd::sigma);
}
