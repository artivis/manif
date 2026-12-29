#include <gtest/gtest.h>

#include "manif/Sim3.h"

#include "../common_tester.h"

using namespace manif;

TEST(TEST_Sim3, TEST_Sim3_CONSTRUCTOR_DATATYPE)
{
  Sim3d sim3((Sim3d::DataType() << 1,2,3,0,0,0,1,1).finished());

  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(0));
  EXPECT_DOUBLE_EQ(2, sim3.coeffs()(1));
  EXPECT_DOUBLE_EQ(3, sim3.coeffs()(2));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(3));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(4));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(5));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(6));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(7));
}

TEST(TEST_Sim3, TEST_Sim3_CONSTRUCTOR_QUAT)
{
  Sim3d sim3(
    Sim3d::Translation(1,2,3), Eigen::Quaterniond(1,0,0,0), 1
  );

  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(0));
  EXPECT_DOUBLE_EQ(2, sim3.coeffs()(1));
  EXPECT_DOUBLE_EQ(3, sim3.coeffs()(2));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(3));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(4));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(5));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(6));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(7));
}

TEST(TEST_Sim3, TEST_Sim3_CONSTRUCTOR_ANGLE_AXIS)
{
  Sim3d sim3(
    Sim3d::Translation(1,2,3),
    Eigen::AngleAxis<double>(0, Eigen::Vector3d::UnitX()),
    1
  );

  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(0));
  EXPECT_DOUBLE_EQ(2, sim3.coeffs()(1));
  EXPECT_DOUBLE_EQ(3, sim3.coeffs()(2));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(3));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(4));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(5));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(6));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(7));
}

TEST(TEST_Sim3, TEST_Sim3_CONSTRUCTOR_ROLL_PITCH_YAW)
{
  Eigen::Isometry3d h = Eigen::Translation3d(1,2,3) * Eigen::Quaterniond::Identity();
  Sim3d sim3(h, 1);

  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(0));
  EXPECT_DOUBLE_EQ(2, sim3.coeffs()(1));
  EXPECT_DOUBLE_EQ(3, sim3.coeffs()(2));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(3));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(4));
  EXPECT_DOUBLE_EQ(0, sim3.coeffs()(5));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(6));
  EXPECT_DOUBLE_EQ(1, sim3.coeffs()(7));
}

#ifndef MANIF_NO_DEBUG

TEST(TEST_Sim3, TEST_Sim3_CONSTRUCTOR_NOT_NORMALIZED_ARGS)
{
  // EXPECT_THROW(
  //   Sim3d sim3(Sim3d(1, 2, 3, 1, 1, 1, 1, 0)),
  //   manif::invalid_argument
  // );

  EXPECT_THROW(
    Sim3d sim3((Sim3d::DataType() << 1, 2, 3, 1, 1, 1, 1, 0).finished()),
    manif::invalid_argument
  );

  EXPECT_THROW(
    Sim3d sim3((Sim3d::DataType() << 1, 2, 3, 0, 0, 0, 1, 0).finished()),
    manif::invalid_argument
  );

  try {
    Sim3d sim3((Sim3d::DataType() << 1, 2, 3, 1, 1, 1, 1, 0).finished());
  } catch (manif::invalid_argument& e) {
    EXPECT_FALSE(std::string(e.what()).empty());
  }
}

TEST(TEST_Sim3, TEST_Sim3_CONSTRUCTOR_UNNORMALIZED)
{
  using DataType = typename Sim3d::DataType;
  EXPECT_THROW(
    Sim3d(DataType::Random()*10.), manif::invalid_argument
  );
}

TEST(TEST_Sim3, TEST_Sim3_NORMALIZE)
{
  using DataType = Sim3d::DataType;
  DataType data = DataType::Random() * 100.;

  data(7) = 1; // scale ain't normalized

  EXPECT_THROW(
    Sim3d a(data), manif::invalid_argument
  );

  Eigen::Map<Sim3d> map(data.data());
  map.normalize();

  EXPECT_NO_THROW(
    Sim3d b = map
  );
}

#endif

// Small angle with very large/small scale: those regimes used to hit the
// singularities of the closed forms of W, W2 and Qs.
TEST(TEST_Sim3, TEST_Sim3_JACOBIANS_SMALL_ANGLE_EXTREME_SCALE)
{
  using Tangent = Sim3d::Tangent;
  using Jacobian = Sim3d::Jacobian;

  for (const double theta : {0., 1e-12, 1e-8, 1e-4, 5e-2}) {
    for (const double sigma : {-9., -1., 1., 9.}) {
      Tangent tau;
      tau.coeffs() << 0.3, -0.2, 0.5, 0.6*theta, 0., 0.8*theta, sigma;

      const Jacobian Jr = tau.rjac();
      const Jacobian Jl = tau.ljac();

      ASSERT_TRUE(Jr.allFinite()) << "theta=" << theta << " sigma=" << sigma;
      ASSERT_TRUE(Jl.allFinite()) << "theta=" << theta << " sigma=" << sigma;

      // Jl = Ad(Exp(tau)) Jr
      EXPECT_LT((Jl - tau.exp().adj()*Jr).norm(), 1e-8*(1. + Jl.norm()))
        << "theta=" << theta << " sigma=" << sigma;

      // Jr Jr^-1 = I
      EXPECT_LT((Jr*tau.rjacinv() - Jacobian::Identity()).norm(), 1e-8)
        << "theta=" << theta << " sigma=" << sigma;

      // Exp(tau + w) = Exp(tau) Exp(Jr w) at first order
      const Tangent w(Tangent::DataType::Random()*1e-6);
      const Tangent pert = (tau + w).exp().rminus(tau.exp());
      const Tangent lin(Jr*w.coeffs());
      EXPECT_LT((pert.coeffs() - lin.coeffs()).norm(), 1e-9)
        << "theta=" << theta << " sigma=" << sigma;
    }
  }
}

MANIF_TEST(Sim3d);

MANIF_TEST_MAP(Sim3d);

MANIF_TEST_JACOBIANS(Sim3d);

MANIF_RUN_ALL_TEST;
