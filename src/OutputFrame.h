#ifndef SRC_OUTPUTFRAME_H
#define SRC_OUTPUTFRAME_H

#include <Eigen/Core>
#include <Eigen/Geometry>

// Published outputs have their Y axis flipped. The flip is applied to the estimate before the
// output anchor, so a ground-truth anchor still places the start correctly.

// reflection across the XZ plane
inline Eigen::Matrix3d OutputFlipY()
{
    return Eigen::Vector3d(1.0, -1.0, 1.0).asDiagonal();
}

// mirror a pose: position y is negated and the rotation is conjugated so it stays proper
inline Eigen::Isometry3d FlipOutputY(const Eigen::Isometry3d &T)
{
    const Eigen::Matrix3d F = OutputFlipY();
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.linear() = F * T.linear() * F;
    out.translation() = F * T.translation();
    return out;
}

// mirror a point
inline Eigen::Vector3d FlipOutputY(const Eigen::Vector3d &p)
{
    return OutputFlipY() * p;
}

// points: sonar-start frame -> flipped output frame, as T_out_b0 * F * T_b_s
inline Eigen::Matrix4f FlippedPointTransform(const Eigen::Isometry3d &T_out_b0, const Eigen::Isometry3d &T_b_s)
{
    Eigen::Affine3d flip = Eigen::Affine3d::Identity();
    flip.linear() = OutputFlipY();
    return (Eigen::Affine3d(T_out_b0.matrix()) * flip * Eigen::Affine3d(T_b_s.matrix())).matrix().cast<float>();
}

#endif //SRC_OUTPUTFRAME_H
