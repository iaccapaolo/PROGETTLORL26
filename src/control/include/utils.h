#ifndef UTILS_H
#define UTILS_H

#include <vector>
#include "kdl/frames.hpp"
#include "Eigen/Dense"

typedef Eigen::Matrix<double, 6, 1> Vector6d;

inline Eigen::Vector3d toEigen(const KDL::Vector& v)
{
    return Eigen::Vector3d(v.x(), v.y(), v.z());
}

inline Eigen::Matrix3d toEigen(const KDL::Rotation& M)
{
    Eigen::Matrix3d E;
    for (unsigned int i = 0; i < 9; ++i)
        E(i/3, i%3) = M.data[i];
    return E;
}

inline std::vector<double> toStdVector(const Eigen::VectorXd& V)
{
    return std::vector<double>(V.data(), V.data() + V.size());
}

inline Eigen::Matrix3d skew(const Eigen::Vector3d& t)
{
    Eigen::Matrix3d t_hat;
    t_hat <<     0, -t[2],  t[1],
              t[2],     0, -t[0],
             -t[1],  t[0],     0;
    return t_hat;
}

// pseudoinversa dalla SVD: i valori singolari sotto tolerance valgono zero
template <class MatT>
Eigen::Matrix<typename MatT::Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime>
pseudoinverse(const MatT &mat, typename MatT::Scalar tolerance = typename MatT::Scalar{1e-4})
{
    typedef typename MatT::Scalar Scalar;
    auto svd = mat.jacobiSvd(Eigen::ComputeFullU | Eigen::ComputeFullV);
    const auto &singularValues = svd.singularValues();
    Eigen::Matrix<Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> singularValuesInv(mat.cols(), mat.rows());
    singularValuesInv.setZero();
    for (unsigned int i = 0; i < singularValues.size(); ++i) {
        if (singularValues(i) > tolerance)
            singularValuesInv(i, i) = Scalar{1} / singularValues(i);
    }
    return svd.matrixV() * singularValuesInv * svd.matrixU().adjoint();
}

// errore di orientamento di R_e rispetto a R_d (asse per seno dell'angolo)
inline Eigen::Vector3d computeOrientationError(const Eigen::Matrix3d &_R_d, const Eigen::Matrix3d &_R_e)
{
    return 0.5*(skew(_R_e.col(0))*_R_d.col(0) + skew(_R_e.col(1))*_R_d.col(1) + skew(_R_e.col(2))*_R_d.col(2));
}

inline Eigen::Vector3d computeLinearError(const Eigen::Vector3d &_p_d, const Eigen::Vector3d &_p_e)
{
    return _p_d - _p_e;
}

#endif