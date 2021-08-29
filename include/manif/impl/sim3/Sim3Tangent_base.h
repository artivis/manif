#ifndef _MANIF_MANIF_SIM3TANGENT_BASE_H_
#define _MANIF_MANIF_SIM3TANGENT_BASE_H_

#include "manif/impl/sim3/Sim3_properties.h"
#include "manif/impl/tangent_base.h"
#include "manif/impl/rxso3/RxSO3Tangent_map.h"

namespace manif {

//
// Tangent
//

/**
 * @brief The base class of the Sim3 tangent.
 * @note See Appendix D of the paper.
 */
template <typename _Derived>
struct Sim3TangentBase : TangentBase<_Derived>
{
private:

  using Base = TangentBase<_Derived>;
  using Type = Sim3TangentBase<_Derived>;

public:

  MANIF_TANGENT_TYPEDEF
  MANIF_INHERIT_TANGENT_OPERATOR

  using LinBlock = typename DataType::template FixedSegmentReturnType<3>::Type;
  using AngBlock = typename DataType::template FixedSegmentReturnType<3>::Type;
  using ScaBlock = typename DataType::template FixedSegmentReturnType<1>::Type;
  using ConstLinBlock = typename DataType::template ConstFixedSegmentReturnType<3>::Type;
  using ConstAngBlock = typename DataType::template ConstFixedSegmentReturnType<3>::Type;
  using ConstScaBlock = typename DataType::template ConstFixedSegmentReturnType<1>::Type;

  using Base::data;
  using Base::coeffs;

protected:

  using Base::derived;

  MANIF_DEFAULT_CONSTRUCTOR(Sim3TangentBase)

public:

  MANIF_TANGENT_ML_ASSIGN_OP(Sim3TangentBase)

  // Tangent common API

  /**
   * @brief Hat operator of Sim3.
   * @return An element of the Lie algebra sim3.
   */
  LieAlg hat() const;

  /**
   * @brief Get the Sim3 element.
   * @param[out] -optional- J_m_t Jacobian of the Sim3 element wrt this.
   * @return The Sim3 element.
   * @note This is the exp() map with the argument in vector form.
   */
  LieGroup exp(OptJacobianRef J_m_t = {}) const;

  /**
   * @brief This function is deprecated.
   * Please considere using
   * @ref exp instead.
   */
  MANIF_DEPRECATED
  LieGroup retract(OptJacobianRef J_m_t = {}) const;

  /**
   * @brief Get the right Jacobian of Sim3.
   */
  Jacobian rjac() const;

  /**
   * @brief Get the left Jacobian of Sim3.
   */
  Jacobian ljac() const;

  /**
   * @brief Get the inverse right Jacobian of Sim3.
   */
  Jacobian rjacinv() const;

  /**
   * @brief Get the inverse left Jacobian of Sim3.
   */
  Jacobian ljacinv() const;

  /**
   * @brief
   * @return
   */
  Jacobian smallAdj() const;

  // Sim3Tangent specific API

  //! @brief Get the linear part.
  LinBlock lin();
  const ConstLinBlock lin() const;

  //! @brief Get the angular part.
  AngBlock ang();
  const ConstAngBlock ang() const;

  //! @brief Get the scale part.
  ScaBlock sca();
  const ConstScaBlock sca() const;

// protected:

  const Eigen::Map<const RxSO3Tangent<Scalar>> asRxSO3() const;
  Eigen::Map<RxSO3Tangent<Scalar>> asRxSO3();

  const Eigen::Map<const SO3Tangent<Scalar>> asSO3() const;
  Eigen::Map<SO3Tangent<Scalar>> asSO3();

  /**
   * @brief Scalar coefficients of the Sim3 left Jacobian blocks.
   *
   * With Omega = [theta]x, W  = A I + B Omega + C Omega^2 (the matrix W),
   * and W2 = A2 I + B2 Omega + C2 Omega^2 (the sigma-column block).
   * Bs and Cs are the derivatives of B and C wrt theta^2,
   * i.e. B' / (2 theta) and C' / (2 theta).
   */
  struct JacCoeffs {
    Scalar A, B, C, Bs, Cs, A2, B2, C2;
  };

  static JacCoeffs computeJacCoeffs(const Scalar theta_sq, const Scalar sigma);

  static Jacobian computeLjac(const Eigen::Matrix<Scalar, 7, 1>& c);

  static void fillW(
    Eigen::Ref<Eigen::Matrix<Scalar, 3, 3>> W,
    const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi,
    const Scalar sigma
  );
  static void fillWinv(
    Eigen::Ref<Eigen::Matrix<Scalar, 3, 3>> W,
    const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi,
    const Scalar sigma
  );
  static Eigen::Matrix<Scalar, 3, 3> computeW(
    const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi,
    const Scalar sigma
  );
  static Eigen::Matrix<Scalar, 3, 3> computeWinv(
    const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi,
    const Scalar sigma
  );
};

template <typename _Derived>
typename Sim3TangentBase<_Derived>::LieGroup
Sim3TangentBase<_Derived>::exp(OptJacobianRef J_m_t) const
{
  if (J_m_t) {
    *J_m_t = rjac();
  }

  const Eigen::Map<const RxSO3Tangent<Scalar>> RxSO3tan = asRxSO3();

  return LieGroup(
    computeW(RxSO3tan.ang(), RxSO3tan.s())*lin(), RxSO3tan.exp()
  );
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::LieGroup
Sim3TangentBase<_Derived>::retract(OptJacobianRef J_m_t) const
{
  return exp(J_m_t);
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::LieAlg
Sim3TangentBase<_Derived>::hat() const
{
  LieAlg hat;
  hat.template topLeftCorner<3, 3>() = asRxSO3().hat();
  hat.template topRightCorner<3, 1>() = lin();
  hat.template bottomRows<1>().setZero();

  return hat;
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::Jacobian
Sim3TangentBase<_Derived>::rjac() const
{
  /// this is
  ///       rjac =  | W(-tau)  Qs(-tau)  W2(-tau).rho |
  ///               | 0       rjac(SO3)       0       |
  ///               | 0           0           1       |
  ///
  /// that is rjac(tau) = ljac(-tau),
  /// considering vee(log(g)) = (v;w;s)

  return computeLjac(-coeffs());
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::Jacobian
Sim3TangentBase<_Derived>::ljac() const
{
  return computeLjac(coeffs());
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::Jacobian
Sim3TangentBase<_Derived>::computeLjac(const Eigen::Matrix<Scalar, 7, 1>& c)
{
  /// this is
  ///       ljac =  | W    Qs    -W2.rho |
  ///               | 0  ljac(SO3)   0   |
  ///               | 0    0         1   |
  ///
  /// with Qs = [W.rho]x.ljac(SO3) - B [rho]x + C ([rho]x.Omega - 2 Omega.[rho]x)
  ///           + 2 (Bs Omega + Cs Omega^2) rho theta^T
  /// and Omega = [theta]x,
  /// considering vee(log(g)) = (v;w;s)

  using Vector3 = Eigen::Matrix<Scalar, 3, 1>;
  using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;

  const Vector3 rho = c.template head<3>();
  const Vector3 theta = c.template segment<3>(3);
  const Matrix3 I = Matrix3::Identity();

  const JacCoeffs k = computeJacCoeffs(theta.squaredNorm(), c(6));

  const Matrix3 Omega  = skew(theta);
  const Matrix3 Omega2 = Omega * Omega;
  const Matrix3 Rho    = skew(rho);

  const Matrix3 W  = k.A  * I + k.B  * Omega + k.C  * Omega2;
  const Matrix3 W2 = k.A2 * I + k.B2 * Omega + k.C2 * Omega2;

  const Matrix3 Jl_so3 = Eigen::Map<const SO3Tangent<Scalar>>(c.data()+3).ljac();

  Jacobian Jl;

  Jl.template topLeftCorner<3,3>() = W;

  Jl.template block<3,3>(0,3) =
    skew(Vector3(W * rho)) * Jl_so3 - k.B * Rho +
    k.C * (Rho * Omega - Scalar(2) * Omega * Rho) +
    Scalar(2) * Matrix3(
      (k.Bs * Omega + k.Cs * Omega2) * rho * theta.transpose()
    );

  Jl.template topRightCorner<3,1>() = -(W2 * rho);

  Jl.template block<3,3>(3,3) = Jl_so3;

  Jl.template bottomLeftCorner<4,3>().setZero();
  Jl.template block<3,1>(3,6).setZero();
  Jl.template block<1,3>(6,3).setZero();
  Jl(6, 6) = Scalar(1);

  return Jl;
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::Jacobian
Sim3TangentBase<_Derived>::rjacinv() const
{
  return rjac().inverse();
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::Jacobian
Sim3TangentBase<_Derived>::ljacinv() const
{
  return ljac().inverse();
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::JacCoeffs
Sim3TangentBase<_Derived>::computeJacCoeffs(
  const Scalar theta_sq, const Scalar sigma
) {
  using std::abs;
  using std::cos;
  using std::exp;
  using std::sin;
  using std::sqrt;

  const Scalar one(1);
  const Scalar two(2);

  JacCoeffs k;

  // With z = sigma + i theta, g(z) = (e^z - 1) / z and h(z) = (g(z) - 1) / z:
  //   A = g(sigma),  B = Im g(z) / theta,  C = (A - Re g(z)) / theta^2,
  //   A2 = h(sigma), B2 = Im h(z) / theta, C2 = (A2 - Re h(z)) / theta^2.
  // The closed forms (last case) are singular at theta=0 and sigma=0, so:
  //   - |sigma| < 1 and small theta, or |sigma| < 0.1: power series of g and h,
  //   - small theta and |sigma| >= 1: expansion in theta^2 (see below),
  //   - otherwise: closed forms.
  // The series terms are tracked in a way that avoids any division by theta:
  //   x_k = Re z^k, u_k = Im z^k / theta, v_k = (sigma^k - x_k) / theta^2
  // and their derivatives wrt theta^2 (xs_k, us_k, vs_k).
  const bool use_series =
    (theta_sq + sigma * sigma <= Scalar(64)) &&
    ((theta_sq < Scalar(1e-2) && abs(sigma) < Scalar(1)) ||
     abs(sigma) < Scalar(0.1));

  if (use_series) {
    Scalar p(1), x(1), u(0), v(0), xs(0), us(0), vs(0);
    // 1 / (k+1)!
    Scalar c(1);

    k.A = k.B = k.C = k.Bs = k.Cs = k.A2 = k.B2 = k.C2 = Scalar(0);

    for (int i = 0; i < 40; ++i) {
      // 1 / (k+2)!
      const Scalar d = c / Scalar(i + 2);

      k.A  += c * p;
      k.B  += c * u;
      k.C  += c * v;
      k.Bs += c * us;
      k.Cs += c * vs;
      k.A2 += d * p;
      k.B2 += d * u;
      k.C2 += d * v;

      const Scalar u_next  = x + sigma * u;
      const Scalar x_next  = sigma * x - theta_sq * u;
      const Scalar v_next  = sigma * v + u;
      const Scalar us_next = xs + sigma * us;
      const Scalar xs_next = sigma * xs - u - theta_sq * us;
      const Scalar vs_next = sigma * vs + us;

      u = u_next; x = x_next; v = v_next;
      us = us_next; xs = xs_next; vs = vs_next;
      p *= sigma;
      c = d;
    }

    return k;
  }

  // Small theta with |sigma| >= 1 (or too large for the power series above):
  // expand in theta^2 around the real axis instead. Taylor expanding g(z)
  // at z = sigma + i theta gives, for any f in {g, h},
  //   f(sigma)           =  f
  //   Im f(z) / theta    =  sum_k (-1)^k theta^(2k) f^(2k+1)(sigma) / (2k+1)!
  //   (f - Re f(z)) / theta^2 = sum_k (-1)^k theta^(2k) f^(2k+2)(sigma) / (2k+2)!
  // with g^(n)(sigma) = (e^sigma - n g^(n-1)(sigma)) / sigma and
  // h^(n) = g^(n) - g^(n+1) (since h = g - g').
  if (theta_sq < Scalar(1e-2)) {
    const int N = 10;
    // 1 / n!
    const Scalar inv_fact[N] = {
      Scalar(1), Scalar(1), Scalar(1. / 2), Scalar(1. / 6), Scalar(1. / 24),
      Scalar(1. / 120), Scalar(1. / 720), Scalar(1. / 5040),
      Scalar(1. / 40320), Scalar(1. / 362880)
    };

    Scalar g[N], h[N - 1];
    const Scalar e = exp(sigma);
    g[0] = (e - one) / sigma;
    for (int n = 1; n < N; ++n) {
      g[n] = (e - Scalar(n) * g[n - 1]) / sigma;
    }
    for (int n = 0; n < N - 1; ++n) {
      h[n] = g[n] - g[n + 1];
    }

    Scalar B(0), C(0), Bs(0), Cs(0), B2(0), C2(0);
    // theta^(2k) and theta^(2(k-1))
    Scalar s_k(1), s_km1(1);
    for (int i = 0; i < 4; ++i) {
      const Scalar sign = (i % 2 == 0) ? one : -one;
      const Scalar fb = sign * inv_fact[2 * i + 1];
      const Scalar fc = sign * inv_fact[2 * i + 2];

      B  += s_k * fb * g[2 * i + 1];
      C  += s_k * fc * g[2 * i + 2];
      B2 += s_k * fb * h[2 * i + 1];
      C2 += s_k * fc * h[2 * i + 2];
      if (i > 0) {
        Bs += Scalar(i) * s_km1 * fb * g[2 * i + 1];
        Cs += Scalar(i) * s_km1 * fc * g[2 * i + 2];
      }

      s_km1 = s_k;
      s_k *= theta_sq;
    }

    k.A = g[0]; k.B = B; k.C = C; k.Bs = Bs; k.Cs = Cs;
    k.A2 = h[0]; k.B2 = B2; k.C2 = C2;

    return k;
  }

  const Scalar theta   = sqrt(theta_sq);
  const Scalar sigma_sq = sigma * sigma;
  const Scalar s       = exp(sigma);
  const Scalar sin_t   = sin(theta);
  const Scalar cos_t   = cos(theta);
  const Scalar n_sq    = sigma_sq + theta_sq;

  k.A = (s - one) / sigma;
  k.B = (theta * (one - s * cos_t) + s * sigma * sin_t) / (theta * n_sq);
  k.C = (k.A - (sigma * (s * cos_t - one) + theta * s * sin_t) / n_sq) / theta_sq;

  // B' and C', the derivatives of B and C wrt theta
  const Scalar Bp =
    (sigma * (s * cos_t - k.A + theta_sq * k.C) + theta * s * sin_t -
     (sigma_sq + two * theta_sq) * k.B) / (theta * n_sq);
  const Scalar Cp =
    (sigma * s * sin_t - theta * s * cos_t + theta * k.A -
     sigma * theta * k.B - (two * sigma_sq + Scalar(3) * theta_sq) * theta * k.C) /
    (theta_sq * n_sq);

  k.Bs = Bp / (two * theta);
  k.Cs = Cp / (two * theta);

  k.A2 = (k.A - one) / sigma;
  k.B2 = (one - k.A + sigma * k.B + theta_sq * k.C) / n_sq;
  k.C2 = (k.A - one - sigma * k.B + sigma_sq * k.C) / (sigma * n_sq);

  return k;
}


template <typename _Derived>
typename Sim3TangentBase<_Derived>::Jacobian
Sim3TangentBase<_Derived>::smallAdj() const
{
  /// this is
  ///       ad(g) = |  Omega+I.s   V   -v |
  ///               |      0     Omega  0 |
  ///               |      0       0    0 |
  ///
  /// with Omega = [w]x & V = [v]x
  ///
  /// considering vee(log(g)) = (v;w;s)

  Jacobian smallAdj;
  smallAdj.template block<3,3>(3,3) = skew(ang());

  smallAdj.template topLeftCorner<3,3>() =
    smallAdj.template block<3,3>(3,3) +
    coeffs()(6) * Eigen::Matrix<Scalar,3,3>::Identity();

  smallAdj.template block<3,3>(0,3) = skew(lin());
  smallAdj.template topRightCorner<3,1>() = -lin();

  smallAdj.template bottomLeftCorner<4,3>().setZero();
  smallAdj.template bottomRightCorner<4,1>().setZero();
  smallAdj.template block<1,3>(6,3).setZero();

  return smallAdj;
}

// Sim3Tangent specific API

template <typename _Derived>
typename Sim3TangentBase<_Derived>::LinBlock
Sim3TangentBase<_Derived>::lin()
{
  return coeffs().template head<3>();
}

template <typename _Derived>
const typename Sim3TangentBase<_Derived>::ConstLinBlock
Sim3TangentBase<_Derived>::lin() const
{
  return coeffs().template head<3>();
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::AngBlock
Sim3TangentBase<_Derived>::ang()
{
  return coeffs().template segment<3>(3);
}

template <typename _Derived>
const typename Sim3TangentBase<_Derived>::ConstAngBlock
Sim3TangentBase<_Derived>::ang() const
{
  return coeffs().template segment<3>(3);
}

template <typename _Derived>
typename Sim3TangentBase<_Derived>::ScaBlock
Sim3TangentBase<_Derived>::sca()
{
  return coeffs().template tail<1>();
}

template <typename _Derived>
const typename Sim3TangentBase<_Derived>::ConstScaBlock
Sim3TangentBase<_Derived>::sca() const
{
  return coeffs().template tail<1>();
}

template <typename _Derived>
const Eigen::Map<const RxSO3Tangent<typename Sim3TangentBase<_Derived>::Scalar>>
Sim3TangentBase<_Derived>::asRxSO3() const
{
  return Eigen::Map<const RxSO3Tangent<Scalar>>(coeffs().data()+3);
}

template <typename _Derived>
Eigen::Map<RxSO3Tangent<typename Sim3TangentBase<_Derived>::Scalar>>
Sim3TangentBase<_Derived>::asRxSO3()
{
  return Eigen::Map<RxSO3Tangent<Scalar>>(coeffs().data()+3);
}

template <typename _Derived>
const Eigen::Map<const SO3Tangent<typename Sim3TangentBase<_Derived>::Scalar>>
Sim3TangentBase<_Derived>::asSO3() const
{
  return Eigen::Map<const SO3Tangent<Scalar>>(coeffs().data()+3);
}

template <typename _Derived>
Eigen::Map<SO3Tangent<typename Sim3TangentBase<_Derived>::Scalar>>
Sim3TangentBase<_Derived>::asSO3()
{
  return Eigen::Map<SO3Tangent<Scalar>>(coeffs().data()+3);
}

template <typename _Derived>
void Sim3TangentBase<_Derived>::fillW(
  Eigen::Ref<Eigen::Matrix<Scalar, 3, 3>> W,
  const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi,
  const Scalar sigma
) {
  using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;

  assert_vector_dim(phi, 3);

  // W = A I + B Phi + C Phi^2
  const JacCoeffs k = computeJacCoeffs(phi.squaredNorm(), sigma);

  const Matrix3 Phi = skew(phi);

  W = k.A * Matrix3::Identity() + k.B * Phi + k.C * Phi * Phi;
}

template <typename _Derived>
void Sim3TangentBase<_Derived>::fillWinv(
  Eigen::Ref<Eigen::Matrix<Scalar, 3, 3>> W,
  const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi,
  const Scalar sigma
) {
  using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;
  // using SO3LieAlg = typename SO3Tangent<_Derived>::LieAlg;
  using std::abs;
  using std::cos;
  using std::sin;
  using std::exp;

  assert_vector_dim(phi, 3);

  const Matrix3 I = Matrix3::Identity();
  const Scalar one(1);
  const Scalar half(0.5);

  const Scalar theta = phi.norm();

  // const SO3LieAlg Phi = Eigen::Map<const SO3Tangent<Scalar>>(phi.data()).hat();
  // const SO3LieAlg Phi2 = Phi * Phi;
  const Matrix3 Phi = Eigen::Map<const SO3Tangent<Scalar>>(phi.data()).hat();
  const Matrix3 Phi2 = Phi * Phi;
  const Scalar scale = exp(sigma);

  Scalar A, B, C;
  if (abs(sigma) < Constants<Scalar>::eps) {
    C = one;
    if (abs(theta) < Constants<Scalar>::eps) {
      A = half;
      B = Scalar(1. / 6.);
    } else {
      const Scalar theta_sq = theta * theta;
      A = (one - cos(theta)) / theta_sq;
      B = (theta - sin(theta)) / (theta_sq * theta);
    }
  } else {
    C = (scale - one) / sigma;
    if (abs(theta) < Constants<Scalar>::eps) {
      Scalar sigma_sq = sigma * sigma;
      A = ((sigma - one) * scale + one) / sigma_sq;
      B = (scale * half * sigma_sq + scale - one - sigma * scale) /
          (sigma_sq * sigma);
    } else {
      Scalar theta_sq = theta * theta;
      Scalar a = scale * sin(theta);
      Scalar b = scale * cos(theta);
      Scalar c = theta_sq + sigma * sigma;
      A = (a * sigma + (one - b) * theta) / (theta * c);
      B = (C - ((b - one) * sigma + a * theta) / (c)) * one / (theta_sq);
    }
  }
  W = A * Phi + B * Phi2 + C * I;
}

template <typename _Derived>
Eigen::Matrix<typename Sim3TangentBase<_Derived>::Scalar, 3, 3>
Sim3TangentBase<_Derived>::computeW(
  const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi,
  const Scalar sigma
) {
  Eigen::Matrix<Scalar, 3, 3> W;
  fillW(W, phi, sigma);
  return W;
}

template <typename _Derived>
Eigen::Matrix<typename Sim3TangentBase<_Derived>::Scalar, 3, 3>
Sim3TangentBase<_Derived>::computeWinv(
  const Eigen::Ref<const Eigen::Matrix<Scalar, 3, 1>>& phi, const Scalar sigma
) {
  Eigen::Matrix<Scalar, 3, 3> W;
  fillWinv(W, phi, sigma);
  return W;
}

namespace internal {

//! @brief Generator specialization for Sim3TangentBase objects.
template <typename Derived>
struct GeneratorEvaluator<Sim3TangentBase<Derived>>
{
  static typename Sim3TangentBase<Derived>::LieAlg
  run(const unsigned int i)
  {
    using LieAlg = typename Sim3TangentBase<Derived>::LieAlg;
    using Scalar = typename Sim3TangentBase<Derived>::Scalar;

    switch (i)
    {
      case 0:
      {
        static const LieAlg E0((
          LieAlg() << Scalar(0), Scalar(0), Scalar(0), Scalar(1),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E0;
      }
      case 1:
      {
        static const LieAlg E1((
          LieAlg() << Scalar(0), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(1),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E1;
      }
      case 2:
      {
        static const LieAlg E2((
          LieAlg() << Scalar(0), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(1),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E2;
      }
      case 3:
      {
        static const LieAlg E3((
          LieAlg() << Scalar(0), Scalar(0), Scalar( 0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(-1), Scalar(0),
                      Scalar(0), Scalar(1), Scalar( 0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar( 0), Scalar(0)
        ).finished());
        return E3;
      }
      case 4:
      {
        static const LieAlg E4((
          LieAlg() << Scalar( 0), Scalar(0), Scalar(1), Scalar(0),
                      Scalar( 0), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(-1), Scalar(0), Scalar(0), Scalar(0),
                      Scalar( 0), Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E4;
      }
      case 5:
      {
        static const LieAlg E5((
          LieAlg() << Scalar(0), Scalar(-1), Scalar(0), Scalar(0),
                      Scalar(1), Scalar( 0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar( 0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar( 0), Scalar(0), Scalar(0)
        ).finished());
        return E5;
      }
      case 6:
      {
        static const LieAlg E6((
          LieAlg() << Scalar(1), Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(1), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(1), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E6;
      }
      default:
        MANIF_THROW("Index i must be in [0,6]!", invalid_argument);
        break;
    }

    return LieAlg{};
  }
};

//! @brief Random specialization for Sim3TangentBase objects.
template <typename Derived>
struct RandomEvaluatorImpl<Sim3TangentBase<Derived>>
{
  static void run(Sim3TangentBase<Derived>& m)
  {
    using Scalar = typename Derived::Scalar;

    m.coeffs().template head<3>().setRandom();
    // In ball of radius PI
    m.coeffs().template segment<3>(3) =
      randPointInBall(MANIF_PI).template cast<Scalar>();
    m.coeffs()(6) = Eigen::internal::random<Scalar>();
  }
};

//! @brief Vee specialization for Sim3TangentBase objects.
template <typename Derived>
struct VeeEvaluatorImpl<Sim3TangentBase<Derived>> {
  template <typename TL, typename TR>
  static void run(TL& t, const TR& v) {
    t.coeffs() << v(0, 3), v(1, 3), v(2, 3), v(2, 1), v(0, 2), v(1, 0), v(0, 0);
  }
};

} // namespace internal
} // namespace manif

#endif // _MANIF_MANIF_SIM3TANGENT_BASE_H_
