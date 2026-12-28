#include "manif/DHu.h"
#include "manif/SE3.h"

#include "../common_tester.h"

using namespace manif;

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_DATATYPE)
{
  DHud::DataType values; values << 0,0,0,1, 0,0,0,0;
  DHud dhu(values);

  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(0));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(1));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(2));
  EXPECT_DOUBLE_EQ(1, dhu.coeffs()(3));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(4));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(5));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(6));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(7));
}

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_REAL_DUAL)
{
  Eigen::Quaterniond real(1,0,0,0), dual(0,0,0,0);
  DHud dhu(real, dual);

  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(0));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(1));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(2));
  EXPECT_DOUBLE_EQ(1, dhu.coeffs()(3));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(4));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(5));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(6));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(7));

  EXPECT_EIGEN_NEAR(dhu.real().coeffs(), real.coeffs());
  EXPECT_EIGEN_NEAR(dhu.dual().coeffs(), dual.coeffs());
}

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_T_Q)
{
  DHud dhu(DHud::Translation(1,2,3), Eigen::Quaterniond::Identity());

  // d = 1/2 t q
  EXPECT_DOUBLE_EQ(0,   dhu.coeffs()(0));
  EXPECT_DOUBLE_EQ(0,   dhu.coeffs()(1));
  EXPECT_DOUBLE_EQ(0,   dhu.coeffs()(2));
  EXPECT_DOUBLE_EQ(1,   dhu.coeffs()(3));
  EXPECT_DOUBLE_EQ(0.5, dhu.coeffs()(4));
  EXPECT_DOUBLE_EQ(1,   dhu.coeffs()(5));
  EXPECT_DOUBLE_EQ(1.5, dhu.coeffs()(6));
  EXPECT_DOUBLE_EQ(0,   dhu.coeffs()(7));

  EXPECT_EIGEN_NEAR(DHud::Translation(1,2,3), dhu.translation());
}

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_T_AA)
{
  DHud dhu(DHud::Translation(1,2,3),
           Eigen::AngleAxis<double>(Eigen::Quaterniond::Identity()));

  EXPECT_EIGEN_NEAR(DHud::Translation(1,2,3), dhu.translation());
  EXPECT_EIGEN_NEAR(Eigen::Quaterniond::Identity().coeffs(), dhu.real().coeffs());
}

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_ISOMETRY)
{
  Eigen::Isometry3d h = Eigen::Translation3d(1,2,3) * Eigen::Quaterniond::Identity();

  DHud dhu(h);

  EXPECT_EIGEN_NEAR(DHud::Translation(1,2,3), dhu.translation());
  EXPECT_EIGEN_NEAR(Eigen::Matrix4d(h.matrix()), dhu.transform());
}

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_ROLL_PITCH_YAW)
{
  const double roll = 0.1, pitch = 0.2, yaw = 0.3;
  DHud dhu(1, 2, 3, roll, pitch, yaw);

  const Eigen::Quaterniond q(
    Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX()));

  EXPECT_EIGEN_NEAR(q.coeffs(), dhu.real().coeffs());
  EXPECT_EIGEN_NEAR(DHud::Translation(1,2,3), dhu.translation());
}

TEST(TEST_DHU, TEST_DHU_IDENTITY)
{
  DHud dhu;
  dhu.setIdentity();

  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(0));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(1));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(2));
  EXPECT_DOUBLE_EQ(1, dhu.coeffs()(3));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(4));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(5));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(6));
  EXPECT_DOUBLE_EQ(0, dhu.coeffs()(7));

  const DHud I = DHud::Identity();
  EXPECT_MANIF_NEAR(dhu, I);
}

TEST(TEST_DHU, TEST_DHU_INVERSE)
{
  DHud dhu = DHud::Identity();
  EXPECT_MANIF_NEAR(DHud::Identity(), dhu.inverse());

  // the inverse is the conjugate
  dhu = DHud::Random();
  const DHud dhu_inv = dhu.inverse();

  EXPECT_MANIF_NEAR(dhu.conjugate(), dhu_inv);
  EXPECT_MANIF_NEAR(DHud::Identity(), dhu * dhu_inv);
  EXPECT_MANIF_NEAR(DHud::Identity(), dhu_inv * dhu);
}

TEST(TEST_DHU, TEST_DHU_CONJUGATE_DUAL)
{
  const DHud dhu = DHud::Random();
  const DHud dhu_cd = dhu.conjugatedual();

  EXPECT_EIGEN_NEAR(dhu.real().coeffs(), dhu_cd.real().coeffs());
  EXPECT_EIGEN_NEAR(-dhu.dual().coeffs(), dhu_cd.dual().coeffs());
}

TEST(TEST_DHU, TEST_DHU_MATCHES_SE3)
{
  // DHu is isomorphic to SE3, they share the tangent space
  const DHud a = DHud::Random(), b = DHud::Random();

  const SE3d sa(a.translation(), a.quat());
  const SE3d sb(b.translation(), b.quat());

  EXPECT_EIGEN_NEAR(sa.transform(), a.transform());
  EXPECT_EIGEN_NEAR((sa * sb).transform(), (a * b).transform());
  EXPECT_EIGEN_NEAR(sa.adj(), a.adj());
  EXPECT_EIGEN_NEAR(sa.log().coeffs(), a.log().coeffs());

  const Eigen::Vector3d v = Eigen::Vector3d::Random();
  EXPECT_EIGEN_NEAR(sa.act(v), a.act(v));

  const DHuTangentd tau = DHuTangentd::Random();
  EXPECT_EIGEN_NEAR(SE3Tangentd(tau.coeffs()).exp().transform(), tau.exp().transform());
}

TEST(TEST_DHU, TEST_DHU_SETTERS)
{
  DHud dhu = DHud::Random();
  const DHud::Translation t = dhu.translation();
  const Eigen::Quaterniond q = Eigen::Quaterniond::UnitRandom();

  dhu.quat(q);
  EXPECT_EIGEN_NEAR(t, dhu.translation());
  EXPECT_EIGEN_NEAR(q.coeffs(), dhu.quat().coeffs());
  EXPECT_NO_THROW(DHud tmp = dhu);

  const DHud::Translation t2(4,5,6);
  dhu.translation(t2);
  EXPECT_EIGEN_NEAR(t2, dhu.translation());
  EXPECT_EIGEN_NEAR(q.coeffs(), dhu.quat().coeffs());
  EXPECT_NO_THROW(DHud tmp = dhu);
}

#ifndef MANIF_NO_DEBUG

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_NOT_NORMALIZED_ARGS)
{
  EXPECT_THROW(
    DHud dhu((DHud::DataType() << 1,1,1,1,0,0,0,0).finished()),
    manif::invalid_argument
  );

  // real and dual parts are not orthogonal
  EXPECT_THROW(
    DHud dhu((DHud::DataType() << 0,0,0,1,1,1,1,1).finished()),
    manif::invalid_argument
  );

  try {
    DHud dhu((DHud::DataType() << 1,1,1,1,0,0,0,0).finished());
  } catch (manif::invalid_argument& e) {
    EXPECT_FALSE(std::string(e.what()).empty());
  }
}

TEST(TEST_DHU, TEST_DHU_CONSTRUCTOR_UNNORMALIZED)
{
  using DataType = typename DHud::DataType;
  EXPECT_THROW(
    DHud(DataType::Random()*10.), manif::invalid_argument
  );
}

TEST(TEST_DHU, TEST_DHU_NORMALIZE)
{
  using DataType = DHud::DataType;
  DataType data = DataType::Random() * 100.;

  EXPECT_THROW(
    DHud a(data), manif::invalid_argument
  );

  Eigen::Map<DHud> map(data.data());
  map.normalize();

  EXPECT_NO_THROW(
    DHud b = map
  );

  try {
    DHud b = map;
  } catch (manif::invalid_argument& e) {
    EXPECT_FALSE(true) << e.what();
  }
}

#endif

MANIF_TEST(DHud);

MANIF_TEST_MAP(DHud);

MANIF_TEST_JACOBIANS(DHud);

MANIF_RUN_ALL_TEST;
