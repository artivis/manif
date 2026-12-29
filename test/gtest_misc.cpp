#include <gtest/gtest.h>

#include "manif/manif.h"
#include "manif/algorithms/decasteljau.h"
#include "gtest_manif_utils.h"
#include "gtest_eigen_utils.h"

using namespace manif;

TEST(TEST_MISC, TEST_SKEW)
{
  constexpr double s = 1.5;

  EXPECT_EIGEN_NEAR((Eigen::Matrix2d() << 0., -s, s, 0.).finished(), skew(s));
}

TEST(TEST_MISC, TEST_SKEW3)
{
  EXPECT_EIGEN_NEAR(
    (Eigen::Matrix3d() <<
            0.,  -3.7,   +2.6,
            +3.7,   0.,  -1.5,
            -2.6,   +1.5,   0.).finished(),
    skew(Eigen::Vector3d(1.5, 2.6, 3.7))
  );
}

TEST(TEST_MISC, TEST_SKEWd)
{
  Eigen::VectorXd s(1, 1);
  s << 1.5;

  EXPECT_EIGEN_NEAR((Eigen::Matrix2d() << 0., -1.5, 1.5, 0.).finished(), skew(s));

  s.resize(3, 1);
  s << 1.5, 2.6, 3.7;

  EXPECT_EIGEN_NEAR((Eigen::Matrix3d() <<
            0.,  -3.7,   +2.6,
            +3.7,   0.,  -1.5,
            -2.6,   +1.5,   0.).finished(), skew(s));

  s.resize(5, 1);
  s << 1.5, 2.6, 3.7, 1., 1.;

  EXPECT_THROW(skew(s), manif::runtime_error);
}

TEST(TEST_MISC, TEST_DECASTELJAU)
{
  const std::vector<R2d> points{
    R2d(Eigen::Vector2d(0, 0)),
    R2d(Eigen::Vector2d(1, 2)),
    R2d(Eigen::Vector2d(2, 0)),
    R2d(Eigen::Vector2d(3, -2)),
    R2d(Eigen::Vector2d(4, 0))
  };

  // One segment per pair of consecutive points
  const auto lines = decasteljau(points, 2, 1);
  ASSERT_EQ(4u, lines.size());
  for (std::size_t i=0; i<lines.size(); ++i)
    EXPECT_MANIF_NEAR(points[i+1], lines[i]);

  // Two segments of three points, they share the middle one
  const auto curve = decasteljau(points, 3, 2);
  ASSERT_EQ(12u, curve.size());
  EXPECT_MANIF_NEAR(R2d(Eigen::Vector2d(1, 1)), curve[2]);
  EXPECT_MANIF_NEAR(points[2], curve[5]);
  EXPECT_MANIF_NEAR(R2d(Eigen::Vector2d(3, -1)), curve[8]);
  EXPECT_MANIF_NEAR(points[4], curve[11]);

  // A single segment that uses all the points
  const auto single = decasteljau(points, 5, 1);
  ASSERT_EQ(5u, single.size());
  EXPECT_MANIF_NEAR(points[4], single.back());

  EXPECT_THROW(decasteljau(points, 1, 1), std::runtime_error);
}

TEST(TEST_MISC, TEST_DECASTELJAU_CLOSED)
{
  const std::vector<R2d> points{
    R2d(Eigen::Vector2d(0, 0)),
    R2d(Eigen::Vector2d(1, 2)),
    R2d(Eigen::Vector2d(2, 0)),
    R2d(Eigen::Vector2d(1, -2))
  };

  const auto curve = decasteljau(points, 3, 2, true);
  ASSERT_EQ(12u, curve.size());
  EXPECT_MANIF_NEAR(points[2], curve[5]);
  EXPECT_MANIF_NEAR(points[0], curve[11]);
}

TEST(TEST_MISC, TEST_DECASTELJAU_CLOSED_END)
{
  // Whatever the number of left-over points, a closed curve ends where it starts
  for (unsigned int n=3; n<=8; ++n)
  {
    std::vector<R2d> points;
    for (unsigned int i=0; i<n; ++i)
      points.emplace_back(Eigen::Vector2d(std::cos(2*MANIF_PI*i/n), std::sin(2*MANIF_PI*i/n)));

    for (unsigned int degree=2; degree<=std::min(n, 5u); ++degree)
      EXPECT_MANIF_NEAR(points[0], decasteljau(points, degree, 2, true).back());
  }
}

MANIF_RUN_ALL_TEST;
