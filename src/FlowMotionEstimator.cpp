//
// Built-in motion prior: sparse optical flow + 2D similarity fit, used in
// place of an external odometry source.
//

#include "FlowMotionEstimator.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/calib3d.hpp>

namespace
{
// Keep features this many pixels away from the fan border: the border is a
// static, high-contrast edge that would pull the estimate towards zero motion.
constexpr int kFanBorderPx = 10;
// Same radial / angular margins as Frame::IsMarginalPoint.
constexpr double kRangeMargin = 0.3;
constexpr double kAngleMargin = 0.05;
// Lucas-Kanade settings.
const cv::Size kLkWindow(21, 21);
constexpr int kLkLevels = 3;
// Max forward-backward round-trip error (px) for a track to be kept.
constexpr float kFbThreshold = 1.0f;
// Corner detector settings.
constexpr double kCornerQuality = 0.01;
constexpr double kCornerMinDistance = 7.0;
constexpr int kCornerBlockSize = 7;
// Replay the last motion for at most this many failed frames, then assume
// the sonar is still, so a blank stretch of images cannot cause runaway drift.
constexpr int kMaxCoastFrames = 5;
// Warn when the fitted scale says the images disagree on range.
constexpr double kScaleWarnTolerance = 0.05;
}

FlowMotionEstimator::FlowMotionEstimator(const Params &params, const Eigen::Isometry3d &T_b_s,
                                         rclcpp::Logger logger)
        : mParams(params), mT_b_s(T_b_s), mLogger(logger)
{
    const std::random_device::result_type seed = std::random_device{}();
    mRng.seed(seed);
    RCLCPP_INFO_STREAM(mLogger, "Flow prior: RANSAC shuffle seed " << seed);
}

Eigen::Matrix3d FlowMotionEstimator::PixelFromSonar(const cv::Size &size) const
{
    // Mirrors Frame: mScale = rows / range, mTheta = -pi/2, mTx = cols / 2, mTy = rows,
    // and sonar3Dto2D: p_pixel = T(tx, ty) * R(theta) * S(scale) * p_sonar.
    const double scale = size.height / mParams.range;
    const double theta = -0.5 * M_PI;
    Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
    K(0, 0) = scale * std::cos(theta);
    K(0, 1) = -scale * std::sin(theta);
    K(1, 0) = scale * std::sin(theta);
    K(1, 1) = scale * std::cos(theta);
    K(0, 2) = 0.5 * size.width;
    K(1, 2) = size.height;
    return K;
}

void FlowMotionEstimator::BuildFanMask(const cv::Size &size)
{
    const Eigen::Matrix3d sonar_from_pixel = PixelFromSonar(size).inverse();
    cv::Mat mask(size, CV_8U, cv::Scalar(0));
    for (int v = 0; v < size.height; ++v) {
        auto* row = mask.ptr<unsigned char>(v);
        for (int u = 0; u < size.width; ++u) {
            const Eigen::Vector3d p = sonar_from_pixel * Eigen::Vector3d(u, v, 1.0);
            const double r = std::hypot(p.x(), p.y());
            const double bearing = std::atan2(p.y(), p.x());
            if (r > kRangeMargin && r < mParams.range - kRangeMargin &&
                std::abs(bearing) < 0.5 * mParams.fov - kAngleMargin) {
                row[u] = 255;
            }
        }
    }
    const cv::Mat kernel = cv::getStructuringElement(
            cv::MORPH_RECT, cv::Size(2 * kFanBorderPx + 1, 2 * kFanBorderPx + 1));
    cv::erode(mask, mFanMask, kernel);
}

void FlowMotionEstimator::DetectFeatures(const cv::Mat &img)
{
    mPrevPts.clear();
    cv::goodFeaturesToTrack(img, mPrevPts, mParams.max_features, kCornerQuality, kCornerMinDistance,
                            mFanMask, kCornerBlockSize);
}

bool FlowMotionEstimator::EstimatePixelMotion(const cv::Mat &cur, Eigen::Matrix3d &A_cur_prev)
{
    if (static_cast<int>(mPrevPts.size()) < mParams.min_inliers) {
        RCLCPP_WARN_STREAM(mLogger, "Flow prior: only " << mPrevPts.size() << " features in previous frame");
        return false;
    }

    const cv::TermCriteria criteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
    std::vector<cv::Point2f> fwd, back;
    std::vector<unsigned char> status_fwd, status_back;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(mPrevImg, cur, mPrevPts, fwd, status_fwd, err, kLkWindow, kLkLevels, criteria);
    cv::calcOpticalFlowPyrLK(cur, mPrevImg, fwd, back, status_back, err, kLkWindow, kLkLevels, criteria);

    std::vector<cv::Point2f> src, dst;
    src.reserve(mPrevPts.size());
    dst.reserve(mPrevPts.size());
    for (size_t i = 0; i < mPrevPts.size(); ++i) {
        if (!status_fwd[i] || !status_back[i]) {
            continue;
        }
        const cv::Point2f round_trip = back[i] - mPrevPts[i];
        if (round_trip.dot(round_trip) > kFbThreshold * kFbThreshold) {
            continue;
        }
        // Drop tracks that left the usable part of the fan.
        const int u = cvRound(fwd[i].x), v = cvRound(fwd[i].y);
        if (u < 0 || v < 0 || u >= mFanMask.cols || v >= mFanMask.rows || !mFanMask.at<unsigned char>(v, u)) {
            continue;
        }
        src.push_back(mPrevPts[i]);
        dst.push_back(fwd[i]);
    }
    if (static_cast<int>(src.size()) < mParams.min_inliers) {
        RCLCPP_WARN_STREAM(mLogger, "Flow prior: only " << src.size() << "/" << mPrevPts.size()
                                    << " features tracked");
        return false;
    }

    // Shuffle src and dst together so RANSAC draws different samples each run (see mRng).
    for (size_t n = src.size(); n > 1; --n) {
        const size_t j = std::uniform_int_distribution<size_t>(0, n - 1)(mRng);
        std::swap(src[n - 1], src[j]);
        std::swap(dst[n - 1], dst[j]);
    }

    cv::Mat inliers;
    const cv::Mat A = cv::estimateAffinePartial2D(src, dst, inliers, cv::RANSAC, mParams.ransac_threshold,
                                                  2000, 0.99, 10);
    const int num_inliers = A.empty() ? 0 : cv::countNonZero(inliers);
    if (num_inliers < mParams.min_inliers) {
        RCLCPP_WARN_STREAM(mLogger, "Flow prior: only " << num_inliers << "/" << src.size()
                                    << " RANSAC inliers");
        return false;
    }
    RCLCPP_DEBUG_STREAM(mLogger, "Flow prior: " << num_inliers << "/" << src.size() << " inliers of "
                                 << mPrevPts.size() << " features");

    A_cur_prev = Eigen::Matrix3d::Identity();
    for (int r = 0; r < 2; ++r) {
        for (int c = 0; c < 3; ++c) {
            A_cur_prev(r, c) = A.at<double>(r, c);
        }
    }
    return true;
}

Eigen::Isometry3d FlowMotionEstimator::PixelMotionToSonarMotion(const Eigen::Matrix3d &A_cur_prev) const
{
    // A maps a static point's pixel in the previous image to its pixel in the
    // current one; conjugating by K gives the same map in sonar coordinates,
    // i.e. T_scur_spre (up to a scale that should be ~1).
    const Eigen::Matrix3d K = PixelFromSonar(mPrevImg.size());
    const Eigen::Matrix3d M = K.inverse() * A_cur_prev * K;

    const double scale = std::hypot(M(0, 0), M(1, 0));
    const double yaw = std::atan2(M(1, 0), M(0, 0));
    if (std::abs(scale - 1.0) > kScaleWarnTolerance) {
        RCLCPP_WARN_STREAM(mLogger, "Flow prior: fitted scale " << scale << " ignored");
    }

    // Planar motion only: z, roll and pitch stay zero.
    Eigen::Isometry3d T_scur_spre = Eigen::Isometry3d::Identity();
    T_scur_spre.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T_scur_spre.translation() = Eigen::Vector3d(M(0, 2), M(1, 2), 0.0);
    return T_scur_spre.inverse();
}

Eigen::Isometry3d FlowMotionEstimator::Update(const cv::Mat &gray)
{
    // Light smoothing to suppress speckle before corner detection and LK.
    cv::Mat img;
    cv::GaussianBlur(gray, img, cv::Size(5, 5), 0);

    if (mFanMask.size() != img.size()) {
        BuildFanMask(img.size());
    }
    if (mPrevImg.size() != img.size()) {
        // First frame (or the image size changed): nothing to track against yet.
        mPrevImg = img;
        DetectFeatures(img);
        return mT_b0_bi;
    }

    Eigen::Matrix3d A_cur_prev;
    Eigen::Isometry3d T_spre_scur;
    if (EstimatePixelMotion(img, A_cur_prev)) {
        T_spre_scur = PixelMotionToSonarMotion(A_cur_prev);
        mLastT_spre_scur = T_spre_scur;
        mConsecutiveFailures = 0;
    }
    else {
        ++mConsecutiveFailures;
        T_spre_scur = mConsecutiveFailures <= kMaxCoastFrames ? mLastT_spre_scur
                                                              : Eigen::Isometry3d::Identity();
    }

    // Same frame conventions as Track::PredictCurrentPose, which undoes this with T_b_s.
    mT_b0_bi = mT_b0_bi * mT_b_s * T_spre_scur * mT_b_s.inverse();

    mPrevImg = img;
    DetectFeatures(img);
    return mT_b0_bi;
}
