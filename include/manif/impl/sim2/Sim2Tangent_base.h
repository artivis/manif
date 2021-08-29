#ifndef _MANIF_MANIF_SIM2TANGENT_BASE_H_
#define _MANIF_MANIF_SIM2TANGENT_BASE_H_

#include "manif/impl/sim2/Sim2_properties.h"
#include "manif/impl/tangent_base.h"
#include "manif/impl/rxso2/RxSO2Tangent_map.h"

namespace manif {

//
// Tangent
//

/**
 * @brief The base class of the Sim2 tangent.
 * @note See Appendix D of the paper.
 */
template <typename _Derived>
struct Sim2TangentBase : TangentBase<_Derived>
{
private:

  using Base = TangentBase<_Derived>;
  using Type = Sim2TangentBase<_Derived>;

public:

  MANIF_TANGENT_TYPEDEF
  MANIF_INHERIT_TANGENT_OPERATOR

  using LinBlock = typename DataType::template FixedSegmentReturnType<2>::Type;
  using ConstLinBlock = typename DataType::template ConstFixedSegmentReturnType<2>::Type;

  using Base::data;
  using Base::coeffs;

protected:

  using Base::derived;

  MANIF_DEFAULT_CONSTRUCTOR(Sim2TangentBase)

public:

  MANIF_TANGENT_ML_ASSIGN_OP(Sim2TangentBase)

  // Tangent common API

  /**
   * @brief Hat operator of Sim2.
   * @return An element of the Lie algebra sim2.
   */
  LieAlg hat() const;

  /**
   * @brief Get the Sim2 element.
   * @param[out] -optional- J_m_t Jacobian of the Sim2 element wrt this.
   * @return The Sim2 element.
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
   * @brief Get the right Jacobian of Sim2.
   */
  Jacobian rjac() const;

  /**
   * @brief Get the left Jacobian of Sim2.
   */
  Jacobian ljac() const;

  /**
   * @brief Get the inverse right Jacobian of Sim2.
   */
  Jacobian rjacinv() const;

  /**
   * @brief Get the inverse left Jacobian of Sim2.
   */
  Jacobian ljacinv() const;

  /**
   * @brief
   * @return
   */
  Jacobian smallAdj() const;

  // Sim2Tangent specific API

  //! @brief Get the x component of the translational part.
  Scalar x() const;
  //! @brief Get the y component of the translational part.
  Scalar y() const;
  //! @brief Get the rotational part.
  Scalar angle() const;
  //! @brief Get the scaling part.
  Scalar sigma() const;

  //! @brief Get the linear part.
  LinBlock lin();
  const ConstLinBlock lin() const;

// protected:

  const Eigen::Map<const RxSO2Tangent<Scalar>> asRxSO2() const;
  Eigen::Map<RxSO2Tangent<Scalar>> asRxSO2();

  /**
   * @brief Complex coefficients of the matrices W and W2.
   *
   * With z = sigma + i.phi, g(z) = (e^z - 1) / z and h(z) = (g(z) - 1) / z,
   * W = Re(g) I + Im(g) [1]x and W2 = Re(h) I + Im(h) [1]x.
   */
  static void computeGH(
    const Scalar phi, const Scalar sigma,
    Scalar& g_re, Scalar& g_im, Scalar& h_re, Scalar& h_im
  );

  static void fillW(
    Eigen::Ref<Eigen::Matrix<Scalar, 2, 2>> W, const Scalar phi, const Scalar sigma
  );
  static void fillW2(
    Eigen::Ref<Eigen::Matrix<Scalar, 2, 2>> W2, const Scalar phi, const Scalar sigma
  );
  static void fillWinv(
    Eigen::Ref<Eigen::Matrix<Scalar, 2, 2>> Winv, const Scalar phi, const Scalar sigma
  );
  static Eigen::Matrix<Scalar, 2, 2> computeW(const Scalar phi, const Scalar sigma);
  static Eigen::Matrix<Scalar, 2, 2> computeW2(const Scalar phi, const Scalar sigma);
  static Eigen::Matrix<Scalar, 2, 2> computeWinv(const Scalar phi, const Scalar sigma);

  static Jacobian computeLjac(const Eigen::Matrix<Scalar, 4, 1>& c);
};

template <typename _Derived>
typename Sim2TangentBase<_Derived>::LieGroup
Sim2TangentBase<_Derived>::exp(OptJacobianRef J_m_t) const
{
  if (J_m_t) {
    *J_m_t = rjac();
  }

  return LieGroup(computeW(angle(), sigma())*lin(), asRxSO2().exp());
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::LieGroup
Sim2TangentBase<_Derived>::retract(OptJacobianRef J_m_t) const
{
  return exp(J_m_t);
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::LieAlg
Sim2TangentBase<_Derived>::hat() const
{
  LieAlg hat;
  hat.template topLeftCorner<2, 2>() = asRxSO2().hat();
  hat.template topRightCorner<2, 1>() = lin();
  hat.template bottomRows<1>().setZero();

  return hat;
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Jacobian
Sim2TangentBase<_Derived>::rjac() const
{
  /// this is
  ///       rjac =  | W(-tau)  W2(-tau).[1]x.rho  W2(-tau).rho |
  ///               | 0              1                 0       |
  ///               | 0              0                 1       |
  ///
  /// that is rjac(tau) = ljac(-tau),
  /// considering vee(log(g)) = (v;w;s)

  return computeLjac(-coeffs());
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Jacobian
Sim2TangentBase<_Derived>::ljac() const
{
  /// this is
  ///       ljac =  | W(tau)  -W2(tau).[1]x.rho  -W2(tau).rho |
  ///               | 0              1                0       |
  ///               | 0              0                1       |
  ///
  /// considering vee(log(g)) = (v;w;s)

  return computeLjac(coeffs());
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Jacobian
Sim2TangentBase<_Derived>::computeLjac(const Eigen::Matrix<Scalar, 4, 1>& c)
{
  using Vector2 = Eigen::Matrix<Scalar, 2, 1>;
  using Matrix2 = Eigen::Matrix<Scalar, 2, 2>;

  const Vector2 rho = c.template head<2>();

  Matrix2 W, W2;
  fillW(W, c(2), c(3));
  fillW2(W2, c(2), c(3));

  const Vector2 W2rho = W2 * rho;

  Jacobian Jl = Jacobian::Zero();

  Jl.template topLeftCorner<2,2>() = W;
  Jl.template block<2,1>(0,2) = -(skew(Scalar(1)) * W2rho);
  Jl.template block<2,1>(0,3) = -W2rho;
  Jl(2, 2) = Scalar(1);
  Jl(3, 3) = Scalar(1);

  return Jl;
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Jacobian
Sim2TangentBase<_Derived>::rjacinv() const
{
  return rjac().inverse();
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Jacobian
Sim2TangentBase<_Derived>::ljacinv() const
{
  return ljac().inverse();
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Jacobian
Sim2TangentBase<_Derived>::smallAdj() const
{
  /// this is
  ///       ad(g) = |  Omega+I.s  -[1]x.v  -v |
  ///               |      0         0      0 |
  ///               |      0         0      0 |
  ///
  /// with Omega = [w]x
  ///
  /// considering vee(log(g)) = (v;w;s)

  Jacobian smallAdj;

  smallAdj(0,0) =  sigma();
  smallAdj(1,1) =  sigma();
  smallAdj(1,0) =  angle();
  smallAdj(0,1) = -angle();
  smallAdj(0,2) =  y();
  smallAdj(1,2) = -x();
  smallAdj(0,3) = -x();
  smallAdj(1,3) = -y();

  smallAdj.template bottomRows<2>().setZero();

  return smallAdj;
}

// Sim2Tangent specific API

template <typename _Derived>
typename Sim2TangentBase<_Derived>::LinBlock
Sim2TangentBase<_Derived>::lin()
{
  return coeffs().template head<2>();
}

template <typename _Derived>
const typename Sim2TangentBase<_Derived>::ConstLinBlock
Sim2TangentBase<_Derived>::lin() const
{
  return coeffs().template head<2>();
}

template <typename _Derived>
const Eigen::Map<const RxSO2Tangent<typename Sim2TangentBase<_Derived>::Scalar>>
Sim2TangentBase<_Derived>::asRxSO2() const
{
  return Eigen::Map<const RxSO2Tangent<Scalar>>(coeffs().data()+2);
}

template <typename _Derived>
Eigen::Map<RxSO2Tangent<typename Sim2TangentBase<_Derived>::Scalar>>
Sim2TangentBase<_Derived>::asRxSO2()
{
  return Eigen::Map<RxSO2Tangent<Scalar>>(coeffs().data()+2);
}

template <typename _Derived>
void Sim2TangentBase<_Derived>::computeGH(
  const Scalar phi, const Scalar sigma,
  Scalar& g_re, Scalar& g_im, Scalar& h_re, Scalar& h_im
) {
  using std::cos;
  using std::exp;
  using std::sin;

  const Scalar one(1);
  const Scalar theta = phi;
  const Scalar n_sq = theta * theta + sigma * sigma;

  // The closed forms are singular at z=0 and numerically poor close to it,
  // so we rely on the power series of g and h there. The series is
  // polynomial in (theta, sigma) so that auto-diff can run on it.
  if (n_sq < one) {
    // z^k = (re, im)
    Scalar re(1), im(0);
    // 1 / (k+1)!
    Scalar c(1);

    g_re = g_im = h_re = h_im = Scalar(0);

    for (int k = 0; k < 20; ++k) {
      // 1 / (k+2)!
      const Scalar d = c / Scalar(k + 2);

      g_re += c * re;
      g_im += c * im;
      h_re += d * re;
      h_im += d * im;

      const Scalar re_next = re * sigma - im * theta;
      im = re * theta + im * sigma;
      re = re_next;
      c = d;
    }

    return;
  }

  const Scalar scale = exp(sigma);
  const Scalar e_re = scale * cos(theta) - one;
  const Scalar e_im = scale * sin(theta);

  // g = (e^z - 1) / z
  g_re = (e_re * sigma + e_im * theta) / n_sq;
  g_im = (e_im * sigma - e_re * theta) / n_sq;

  // h = (g - 1) / z
  const Scalar g_re_m1 = g_re - one;
  h_re = (g_re_m1 * sigma + g_im * theta) / n_sq;
  h_im = (g_im * sigma - g_re_m1 * theta) / n_sq;
}

template <typename _Derived>
void Sim2TangentBase<_Derived>::fillW(
  Eigen::Ref<Eigen::Matrix<Scalar, 2, 2>> W, const Scalar phi, const Scalar sigma
) {
  // W = Re(g) I + Im(g) [1]x
  // with g(z) = (e^z - 1) / z and z = sigma + i.theta

  Scalar g_re, g_im, h_re, h_im;
  computeGH(phi, sigma, g_re, g_im, h_re, h_im);

  W << g_re, -g_im,
       g_im,  g_re;
}

template <typename _Derived>
void Sim2TangentBase<_Derived>::fillW2(
  Eigen::Ref<Eigen::Matrix<Scalar, 2, 2>> W2, const Scalar phi, const Scalar sigma
) {
  // W2 = W - dW/dsigma = Re(h) I + Im(h) [1]x
  // with h(z) = (g(z) - 1) / z

  Scalar g_re, g_im, h_re, h_im;
  computeGH(phi, sigma, g_re, g_im, h_re, h_im);

  W2 << h_re, -h_im,
        h_im,  h_re;
}

template <typename _Derived>
void Sim2TangentBase<_Derived>::fillWinv(
  Eigen::Ref<Eigen::Matrix<Scalar, 2, 2>> Winv, const Scalar phi, const Scalar sigma
) {
  // Winv corresponds to the complex number 1/g(z)

  Scalar g_re, g_im, h_re, h_im;
  computeGH(phi, sigma, g_re, g_im, h_re, h_im);

  const Scalar n_sq = g_re * g_re + g_im * g_im;

  Winv << g_re, g_im,
         -g_im, g_re;
  Winv /= n_sq;
}

template <typename _Derived>
Eigen::Matrix<typename Sim2TangentBase<_Derived>::Scalar, 2, 2>
Sim2TangentBase<_Derived>::computeW(const Scalar phi, const Scalar sigma) {
  Eigen::Matrix<Scalar, 2, 2> W;
  fillW(W, phi, sigma);
  return W;
}

template <typename _Derived>
Eigen::Matrix<typename Sim2TangentBase<_Derived>::Scalar, 2, 2>
Sim2TangentBase<_Derived>::computeW2(const Scalar phi, const Scalar sigma) {
  Eigen::Matrix<Scalar, 2, 2> W2;
  fillW2(W2, phi, sigma);
  return W2;
}

template <typename _Derived>
Eigen::Matrix<typename Sim2TangentBase<_Derived>::Scalar, 2, 2>
Sim2TangentBase<_Derived>::computeWinv(const Scalar phi, const Scalar sigma) {
  Eigen::Matrix<Scalar, 2, 2> Winv;
  fillWinv(Winv, phi, sigma);
  return Winv;
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Scalar
Sim2TangentBase<_Derived>::x() const
{
  return coeffs().x();
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Scalar
Sim2TangentBase<_Derived>::y() const
{
  return coeffs().y();
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Scalar
Sim2TangentBase<_Derived>::angle() const
{
  return coeffs().z();
}

template <typename _Derived>
typename Sim2TangentBase<_Derived>::Scalar
Sim2TangentBase<_Derived>::sigma() const
{
  return coeffs().w();
}

namespace internal {

//! @brief Generator specialization for Sim2TangentBase objects.
template <typename Derived>
struct GeneratorEvaluator<Sim2TangentBase<Derived>>
{
  static typename Sim2TangentBase<Derived>::LieAlg
  run(const unsigned int i)
  {
    using LieAlg = typename Sim2TangentBase<Derived>::LieAlg;
    using Scalar = typename Sim2TangentBase<Derived>::Scalar;

    switch (i)
    {
      case 0:
      {
        const static LieAlg E0((
          LieAlg() << Scalar(0), Scalar(0), Scalar(1),
                      Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E0;
      }
      case 1:
      {
        const static LieAlg E1((
          LieAlg() << Scalar(0), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(1),
                      Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E1;
      }
      case 2:
      {
        const static LieAlg E2((
          LieAlg() << Scalar(0), Scalar(-1), Scalar(0),
                      Scalar(1), Scalar( 0), Scalar(0),
                      Scalar(0), Scalar( 0), Scalar(0)
        ).finished());
        return E2;
      }
      case 3:
      {
        const static LieAlg E3((
          LieAlg() << Scalar(1), Scalar(0), Scalar(0),
                      Scalar(0), Scalar(1), Scalar(0),
                      Scalar(0), Scalar(0), Scalar(0)
        ).finished());
        return E3;
      }
      default:
        MANIF_THROW("Index i must be in [0,3]!", invalid_argument);
        break;
    }

    return LieAlg{};
  }
};

//! @brief Random specialization for Sim2TangentBase objects.
template <typename Derived>
struct RandomEvaluatorImpl<Sim2TangentBase<Derived>>
{
  static void run(Sim2TangentBase<Derived>& m)
  {
    m.coeffs().setRandom();             // in [-1,1]
    m.coeffs().coeffRef(2) *= MANIF_PI; // in [-PI,PI]
  }
};

//! @brief Vee specialization for Sim2TangentBase objects.
template <typename Derived>
struct VeeEvaluatorImpl<Sim2TangentBase<Derived>> {
  template <typename TL, typename TR>
  static void run(TL& t, const TR& v) {
    t.coeffs() << v(0, 2), v(1, 2), v(1, 0), v(0, 0);
  }
};

} // namespace internal
} // namespace manif

#endif // _MANIF_MANIF_SIM2TANGENT_BASE_H_
