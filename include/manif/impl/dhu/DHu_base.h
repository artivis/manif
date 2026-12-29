#ifndef _MANIF_MANIF_DHU_BASE_H_
#define _MANIF_MANIF_DHU_BASE_H_

#include "manif/impl/dhu/DHu_properties.h"
#include "manif/impl/lie_group_base.h"
#include "manif/impl/so3/SO3_map.h"

namespace manif {
namespace internal {

/**
 * @brief Dual part of the unit dual quaternion
 * with real part q and translation t, that is d = 1/2 t q.
 */
template <typename Scalar>
Eigen::Quaternion<Scalar>
dualFromTranslation(const Eigen::Matrix<Scalar, 3, 1>& t,
                    const Eigen::Quaternion<Scalar>& q)
{
  const Eigen::Quaternion<Scalar> tq(Scalar(0), t.x(), t.y(), t.z());
  return Eigen::Quaternion<Scalar>((tq * q).coeffs() * Scalar(0.5));
}

} // namespace internal

//
// LieGroup
//

/**
 * @brief The base class of the DHu group (Unit Dual Quaternion).
 * @note The data is stored as s = [p, d] = [px,py,pz,pw, dx,dy,dz,dw]
 * with p (real) a unit quaternion and
 * with d (dual) a quaternion.
 * A dual quaternion s = p + eps d is unit if s . s* = 1, that is if
 * |p| = 1
 * and
 * p . d = 0
 * Such an element encodes the rigid motion of rotation R(p)
 * and translation t = 2 d p*.
 */
template <typename _Derived>
struct DHuBase : LieGroupBase<_Derived>
{
private:

  using Base = LieGroupBase<_Derived>;
  using Type = DHuBase<_Derived>;

public:

  MANIF_GROUP_TYPEDEF
  MANIF_INHERIT_GROUP_AUTO_API
  MANIF_INHERIT_GROUP_OPERATOR

  using Base::coeffs;

  using Rotation       = typename internal::traits<_Derived>::Rotation;
  using Translation    = typename internal::traits<_Derived>::Translation;
  using Transformation = typename internal::traits<_Derived>::Transformation;
  using Isometry       = Eigen::Transform<Scalar, 3, Eigen::Isometry>;

  using QuaternionDataType = Eigen::Quaternion<Scalar>;
  using Real = QuaternionDataType;
  using Dual = QuaternionDataType;

  // LieGroup common API

protected:

  using Base::derived;

  MANIF_DEFAULT_CONSTRUCTOR(DHuBase)

public:

  MANIF_GROUP_ML_ASSIGN_OP(DHuBase)

  /**
   * @brief Get the inverse.
   * @param[out] -optional- J_minv_m Jacobian of the inverse wrt this.
   * @note The inverse of a unit dual quaternion is its conjugate.
   */
  LieGroup inverse(OptJacobianRef J_minv_m = {}) const;

  /**
   * @brief Get the DHu corresponding Lie algebra element in vector form.
   * @param[out] -optional- J_t_m Jacobian of the tangent wrt to this.
   * @return The DHu tangent of this.
   * @note This is the log() map in vector form.
   * @see DHuTangent.
   */
  Tangent log(OptJacobianRef J_t_m = {}) const;

  /**
   * @brief This function is deprecated.
   * Please considere using
   * @ref log instead.
   */
  MANIF_DEPRECATED
  Tangent lift(OptJacobianRef J_t_m = {}) const;

  /**
   * @brief Composition of this and another DHu element.
   * @param[in] m Another DHu element.
   * @param[out] -optional- J_mc_ma Jacobian of the composition wrt this.
   * @param[out] -optional- J_mc_mb Jacobian of the composition wrt m.
   * @return The composition of 'this . m'.
   */
  template <typename _DerivedOther>
  LieGroup compose(const LieGroupBase<_DerivedOther>& m,
                   OptJacobianRef J_mc_ma = {},
                   OptJacobianRef J_mc_mb = {}) const;

  /**
   * @brief Rigid motion action on a 3D point.
   * @param  v A 3D point.
   * @param[out] -optional- J_vout_m The Jacobian of the new object wrt this.
   * @param[out] -optional- J_vout_v The Jacobian of the new object wrt input object.
   * @return The transformed 3D point.
   */
  template <typename _EigenDerived>
  Eigen::Matrix<Scalar, 3, 1>
  act(const Eigen::MatrixBase<_EigenDerived> &v,
      tl::optional<Eigen::Ref<Eigen::Matrix<Scalar, 3, 6>>> J_vout_m = {},
      tl::optional<Eigen::Ref<Eigen::Matrix<Scalar, 3, 3>>> J_vout_v = {}) const;

  /**
   * @brief Get the adjoint matrix of DHu at this.
   */
  Jacobian adj() const;

  // DHu specific functions

  /**
   * @brief Get the quaternion conjugate of both the real and dual parts.
   * @note For a unit dual quaternion, this is the inverse.
   */
  LieGroup conjugate() const;

  /**
   * @brief Get the dual-number conjugate, that is [p, -d].
   */
  LieGroup conjugatedual() const;

  /**
   * Get the transformation matrix (3D isometry).
   * @note T = | R t |
   *           | 0 1 |
   */
  Transformation transform() const;

  /**
   * Get the isometry object (Eigen 3D isometry).
   * @note T = | R t |
   *           | 0 1 |
   */
  Isometry isometry() const;

  /**
   * @brief Get the rotational part of this as a rotation matrix.
   */
  Rotation rotation() const;

  /**
   * @brief Get the rotational part of this as a quaternion.
   * @note This is the real part.
   */
  QuaternionDataType quat() const;

  /**
   * @brief Get the real part of this as a quaternion.
   */
  Real real() const;

  /**
   * @brief Get the dual part of this as a quaternion.
   */
  Dual dual() const;

  /**
   * @brief Get the translational part in vector form.
   * @note t = 2 d p*
   */
  Translation translation() const;

  /**
   * @brief Get the x component of the translational part.
   */
  Scalar x() const;

  /**
   * @brief Get the y component of translational part.
   */
  Scalar y() const;

  /**
   * @brief Get the z component of translational part.
   */
  Scalar z() const;

  /**
   * @brief Normalize the underlying dual quaternion.
   * @note The real part is normalized and
   * the dual part is made orthogonal to it.
   */
  void normalize();

  /**
   * @brief Set the rotational part as a quaternion,
   * the translation is preserved.
   * @param quaternion a unitary quaternion
   */
  void quat(const QuaternionDataType& quaternion);

  /**
   * @brief Set the rotational part as a quaternion,
   * the translation is preserved.
   * @param quaternion an Eigen::Vector representing a unitary quaternion
   */
  template <typename _EigenDerived>
  void quat(const Eigen::MatrixBase<_EigenDerived>& quaternion);

  /**
   * @brief Set the rotational part as a so3 object,
   * the translation is preserved.
   * @param so3 a manif::SO3 object
   */
  void quat(const SO3<Scalar>& so3);

  /**
   * @brief Set the translation of the DHu object,
   * the rotation is preserved.
   * @param translation, 3d-vector representing the translation
   */
  void translation(const Translation& translation);

public: /// @todo make protected

  Eigen::Map<const SO3<Scalar>> asSO3() const
  {
    return Eigen::Map<const SO3<Scalar>>(coeffs().data());
  }

  Eigen::Map<SO3<Scalar>> asSO3()
  {
    return Eigen::Map<SO3<Scalar>>(coeffs().data());
  }
};

template <typename _Derived>
typename DHuBase<_Derived>::LieGroup
DHuBase<_Derived>::inverse(OptJacobianRef J_minv_m) const
{
  if (J_minv_m)
  {
    (*J_minv_m) = -adj();
  }

  return conjugate();
}

template <typename _Derived>
typename DHuBase<_Derived>::Tangent
DHuBase<_Derived>::log(OptJacobianRef J_t_m) const
{
  const SO3Tangent<Scalar> so3tan = asSO3().log();

  Tangent tan;
  tan.coeffs().template head<3>() = so3tan.ljacinv()*translation();
  tan.coeffs().template tail<3>() = so3tan.coeffs();

  if (J_t_m)
  {
    // Jr^-1
    (*J_t_m) = tan.rjacinv();
  }

  return tan;
}

template <typename _Derived>
typename DHuBase<_Derived>::Tangent
DHuBase<_Derived>::lift(OptJacobianRef J_t_m) const
{
  return log(J_t_m);
}

template <typename _Derived>
template <typename _DerivedOther>
typename DHuBase<_Derived>::LieGroup
DHuBase<_Derived>::compose(
    const LieGroupBase<_DerivedOther>& m,
    OptJacobianRef J_mc_ma,
    OptJacobianRef J_mc_mb) const
{
  static_assert(
    std::is_base_of<DHuBase<_DerivedOther>, _DerivedOther>::value,
    "Argument does not inherit from DHuBase !");

  const auto& m_dhu = static_cast<const DHuBase<_DerivedOther>&>(m);

  if (J_mc_ma)
  {
    (*J_mc_ma) = m.inverse().adj();
  }

  if (J_mc_mb)
  {
    J_mc_mb->setIdentity();
  }

  // (p1 + eps d1) (p2 + eps d2) = p1 p2 + eps (p1 d2 + d1 p2)
  const Real p1 = real(), p2 = m_dhu.real();
  const Dual d1 = dual(), d2 = m_dhu.dual();

  Real p = p1 * p2;
  Dual d((p1 * d2).coeffs() + (d1 * p2).coeffs());

  // Project back onto the unit dual quaternions,
  // otherwise the rounding errors accumulate over repeated compositions.
  p.normalize();
  d.coeffs() -= p.coeffs().dot(d.coeffs()) * p.coeffs();

  return LieGroup(p, d);
}

template <typename _Derived>
template <typename _EigenDerived>
Eigen::Matrix<typename DHuBase<_Derived>::Scalar, 3, 1>
DHuBase<_Derived>::act(const Eigen::MatrixBase<_EigenDerived> &v,
                       tl::optional<Eigen::Ref<Eigen::Matrix<Scalar, 3, 6>>> J_vout_m,
                       tl::optional<Eigen::Ref<Eigen::Matrix<Scalar, 3, 3>>> J_vout_v) const
{
  assert_vector_dim(v, 3);
  const Rotation R(rotation());

  if (J_vout_m)
  {
    J_vout_m->template topLeftCorner<3,3>()  =  R;
    J_vout_m->template topRightCorner<3,3>() = -R * skew(v);
  }

  if (J_vout_v)
  {
    (*J_vout_v) = R;
  }

  // v' = p v p* + 2 d p*
  return translation() + R * v;
}

template <typename _Derived>
typename DHuBase<_Derived>::Jacobian
DHuBase<_Derived>::adj() const
{
  /// Ad = | R [t]x R |
  ///      | 0    R   |
  /// considering vee(log(g)) = (rho;theta)

  Jacobian Adj;
  Adj.template topLeftCorner<3,3>() = rotation();
  Adj.template bottomRightCorner<3,3>() =
      Adj.template topLeftCorner<3,3>();
  Adj.template topRightCorner<3,3>().noalias() =
    skew(translation()) * Adj.template topLeftCorner<3,3>();
  Adj.template bottomLeftCorner<3,3>().setZero();

  return Adj;
}

// DHu specific function

template <typename _Derived>
typename DHuBase<_Derived>::Transformation
DHuBase<_Derived>::transform() const
{
  Transformation T = Transformation::Identity();
  T.template topLeftCorner<3,3>()  = rotation();
  T.template topRightCorner<3,1>() = translation();
  return T;
}

template <typename _Derived>
typename DHuBase<_Derived>::Isometry
DHuBase<_Derived>::isometry() const
{
  return Isometry(transform());
}

template <typename _Derived>
typename DHuBase<_Derived>::Rotation
DHuBase<_Derived>::rotation() const
{
  return asSO3().rotation();
}

template <typename _Derived>
typename DHuBase<_Derived>::QuaternionDataType
DHuBase<_Derived>::quat() const
{
  return real();
}

template <typename _Derived>
typename DHuBase<_Derived>::Real
DHuBase<_Derived>::real() const
{
  return Real(coeffs().template head<4>());
}

template <typename _Derived>
typename DHuBase<_Derived>::Dual
DHuBase<_Derived>::dual() const
{
  return Dual(coeffs().template tail<4>());
}

template <typename _Derived>
typename DHuBase<_Derived>::Translation
DHuBase<_Derived>::translation() const
{
  return ((dual() * real().conjugate()).vec() * Scalar(2));
}

template <typename _Derived>
typename DHuBase<_Derived>::LieGroup
DHuBase<_Derived>::conjugate() const
{
  return LieGroup(real().conjugate(), dual().conjugate());
}

template <typename _Derived>
typename DHuBase<_Derived>::LieGroup
DHuBase<_Derived>::conjugatedual() const
{
  return LieGroup(real(), Dual(-dual().coeffs()));
}

template <typename _Derived>
void DHuBase<_Derived>::quat(const QuaternionDataType& quaternion)
{
  quat(quaternion.coeffs());
}

template <typename _Derived>
template <typename _EigenDerived>
void DHuBase<_Derived>::quat(const Eigen::MatrixBase<_EigenDerived>& quaternion)
{
  using std::abs;
  assert_vector_dim(quaternion, 4);
  MANIF_ASSERT(abs(quaternion.norm()-Scalar(1)) <
               Constants<Scalar>::eps,
               "The quaternion is not normalized !",
               invalid_argument);

  const Translation t = translation();
  const QuaternionDataType q(quaternion);

  coeffs().template head<4>() = q.coeffs();
  coeffs().template tail<4>() = internal::dualFromTranslation<Scalar>(t, q).coeffs();
}

template <typename _Derived>
void DHuBase<_Derived>::quat(const SO3<Scalar>& so3)
{
  quat(so3.coeffs());
}

template <typename _Derived>
void DHuBase<_Derived>::translation(const Translation& translation)
{
  coeffs().template tail<4>() =
    internal::dualFromTranslation<Scalar>(translation, real()).coeffs();
}

template <typename _Derived>
typename DHuBase<_Derived>::Scalar
DHuBase<_Derived>::x() const
{
  return translation().x();
}

template <typename _Derived>
typename DHuBase<_Derived>::Scalar
DHuBase<_Derived>::y() const
{
  return translation().y();
}

template <typename _Derived>
typename DHuBase<_Derived>::Scalar
DHuBase<_Derived>::z() const
{
  return translation().z();
}

template <typename _Derived>
void DHuBase<_Derived>::normalize()
{
  coeffs().template head<4>().normalize();
  // the dual part must be orthogonal to the real part
  coeffs().template tail<4>() -=
    coeffs().template head<4>().dot(coeffs().template tail<4>()) *
    coeffs().template head<4>();
}

namespace internal {

//! @brief Random specialization for DHuBase objects.
template <typename Derived>
struct RandomEvaluatorImpl<DHuBase<Derived>>
{
  template <typename T>
  static void run(T& m)
  {
    using Scalar      = typename DHuBase<Derived>::Scalar;
    using Translation = typename DHuBase<Derived>::Translation;
    using LieGroup    = typename DHuBase<Derived>::LieGroup;

    m = LieGroup(Translation::Random(), randQuat<Scalar>());
  }
};

//! @brief Assignment assert specialization for DHuBase objects
template <typename Derived>
struct AssignmentEvaluatorImpl<DHuBase<Derived>>
{
  template <typename T>
  static void run_impl(const T& data)
  {
    using std::abs;
    using std::max;
    using Scalar = typename DHuBase<Derived>::Scalar;
    MANIF_UNUSED_VARIABLE(sizeof(Scalar));

    // |p| = 1
    MANIF_ASSERT(
      abs(data.template head<4>().norm()-Scalar(1)) <
      Constants<Scalar>::eps,
      "DHu real part not normalized !",
      manif::invalid_argument
    );

    // p . d = 0, relative to the magnitude of the translation
    MANIF_ASSERT(
      abs(data.template head<4>().dot(data.template tail<4>())) <
      Constants<Scalar>::eps * max(Scalar(1), data.template tail<4>().norm()),
      "DHu dual part not orthogonal to the real part !",
      manif::invalid_argument
    );
    MANIF_UNUSED_VARIABLE(data);
  }
};

//! @brief Cast specialization for DHuBase objects.
template <typename Derived, typename NewScalar>
struct CastEvaluatorImpl<DHuBase<Derived>, NewScalar> {
  template <typename T>
  static auto run(const T& o) -> typename Derived::template LieGroupTemplate<NewScalar> {
    const typename DHuBase<Derived>::QuaternionDataType q = o.quat();
    const typename DHuBase<Derived>::Translation t = o.translation();

    return typename Derived::template LieGroupTemplate<NewScalar>(
      t.template cast<NewScalar>(), q.template cast<NewScalar>().normalized()
    );
  }
};

} // namespace internal
} // namespace manif

#endif // _MANIF_MANIF_DHU_BASE_H_
