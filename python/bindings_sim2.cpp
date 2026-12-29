#include <pybind11/pybind11.h>
#include <pybind11/operators.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <pybind11/complex.h>

#include "manif/RxSO2.h"
#include "manif/Sim2.h"

#include "bindings_checks.h"
#include "bindings_optional.h"
#include "bindings_lie_group_base.h"
#include "bindings_tangent_base.h"

namespace py = pybind11;

void wrap_Sim2(py::module &m)
{
  using Sim2d = manif::Sim2d;
  using Sim2Tangentd = manif::Sim2Tangentd;
  using Scalar = Sim2d::Scalar;
  using Translation = Sim2d::Translation;

  py::class_<manif::LieGroupBase<Sim2d>, std::unique_ptr<manif::LieGroupBase<Sim2d>, py::nodelete>> Sim2_base(m, "_Sim2Base");
  py::class_<manif::TangentBase<Sim2Tangentd>, std::unique_ptr<manif::TangentBase<Sim2Tangentd>, py::nodelete>> Sim2_tan_base(m, "_Sim2TangentBase");

  py::class_<Sim2d, manif::LieGroupBase<Sim2d>> Sim2(m, "Sim2");
  py::class_<Sim2Tangentd, manif::TangentBase<Sim2Tangentd>> Sim2_tan(m, "Sim2Tangent");

  // group

  wrap_lie_group_base<Sim2d, manif::LieGroupBase<Sim2d>>(
      Sim2,
      [](const Sim2d::DataType& data) {
        check_complex(data(2), data(3));
        check_scale(data(4));
      });

  Sim2.def(py::init([](const Scalar x, const Scalar y, const Scalar theta, const Scalar scale) {
                       check_scale(scale);
                       return Sim2d(x, y, theta, scale);
                   }),
           py::arg("x"), py::arg("y"), py::arg("theta"), py::arg("scale"));
  Sim2.def(py::init([](const Scalar x, const Scalar y,
                       const Scalar real, const Scalar imag, const Scalar scale) {
                       check_complex(real, imag);
                       check_scale(scale);
                       return Sim2d(x, y, real, imag, scale);
                   }),
           py::arg("x"), py::arg("y"), py::arg("real"), py::arg("imag"), py::arg("scale"));
  Sim2.def(py::init([](const Translation& translation,
                       const std::complex<Scalar>& complex, const Scalar scale) {
                       check_complex(complex.real(), complex.imag());
                       check_scale(scale);
                       return Sim2d(translation, complex, scale);
                   }),
           py::arg("translation"), py::arg("complex"), py::arg("scale"));
  Sim2.def(py::init<const Translation&, const manif::RxSO2d&>(),
           py::arg("translation"), py::arg("rxso2"));

  Sim2.def("transform", &Sim2d::transform);
  Sim2.def("rotation", &Sim2d::rotation);

  Sim2.def(
      "translation",
      static_cast<Sim2d::Translation (Sim2d::*)(void) const>(&Sim2d::translation));
  Sim2.def(
      "translation",
      static_cast<void (Sim2d::*)(const Sim2d::Translation&)>(&Sim2d::translation),
      py::arg("translation"));

  Sim2.def(
      "scale",
      static_cast<Sim2d::Scale (Sim2d::*)(void) const>(&Sim2d::scale));
  Sim2.def(
      "scale",
      [](Sim2d& sim2, const Scalar scale) {
          check_scale(scale);
          sim2.scale(scale);
      },
      py::arg("scale"));

  Sim2.def("real", &Sim2d::real);
  Sim2.def("imag", &Sim2d::imag);
  Sim2.def("angle", &Sim2d::angle);
  Sim2.def("x", &Sim2d::x);
  Sim2.def("y", &Sim2d::y);
  Sim2.def("normalize", &Sim2d::normalize);

  // tangent

  wrap_tangent_base<Sim2Tangentd, manif::TangentBase<Sim2Tangentd>>(Sim2_tan);

  Sim2_tan.def(py::init([](const Scalar x, const Scalar y, const Scalar theta, const Scalar sigma) {
                         Sim2Tangentd tangent;
                         tangent.coeffs() << x, y, theta, sigma;
                         return tangent;
                     }),
               py::arg("x"), py::arg("y"), py::arg("theta"), py::arg("sigma"));

  Sim2_tan.def("x", &Sim2Tangentd::x);
  Sim2_tan.def("y", &Sim2Tangentd::y);
  Sim2_tan.def("angle", &Sim2Tangentd::angle);
  Sim2_tan.def("sigma", &Sim2Tangentd::sigma);
}
