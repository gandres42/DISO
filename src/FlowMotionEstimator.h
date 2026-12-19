//
// Built-in motion prior: sparse optical flow + 2D similarity fit, used in
// place of an external odometry source.
//

#ifndef SRC_FLOWMOTIONESTIMATOR_H
#define SRC_FLOWMOTIONESTIMATOR_H

#include <random>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <rclcpp/rclcpp.hpp>

class FlowMotionEstimator
{
public:
    struct Params
    {
        int max_features = 300;        // corners detected per frame
        int min_inliers = 30;          // RANSAC inliers needed to accept an estimate
        double ransac_threshold = 2.0; // reprojection threshold in pixels
        double range = 0.0;            // sonar range in metres (same as Frame)
        double fov = 0.0;              // sonar field of view in radians (same as Frame)
    };

    FlowMotionEstimator(const Params &params, const Eigen::Isometry3d &T_b_s, rclcpp::Logger logger);

    // gray: the grayscale version of the image Frame is built from (same size,
    // so DISO's pixel <-> metre mapping applies). Returns the accumulated body
    // pose T_b0_bi, in the same convention as the external odometry prior.
    Eigen::Isometry3d Update(const cv::Mat &gray);

private:
    // Pixel <-> sonar-plane transform, identical to sonar3Dto2D() for an image of this size.
    Eigen::Matrix3d PixelFromSonar(const cv::Size &size) const;
    void BuildFanMask(const cv::Size &size);
    void DetectFeatures(const cv::Mat &img);
    // Fits the pixel motion prev -> cur; returns false if too few inliers.
    bool EstimatePixelMotion(const cv::Mat &cur, Eigen::Matrix3d &A_cur_prev);
    // Converts a pixel-space similarity into the rigid sonar motion T_spre_scur.
    Eigen::Isometry3d PixelMotionToSonarMotion(const Eigen::Matrix3d &A_cur_prev) const;

    Params mParams;
    Eigen::Isometry3d mT_b_s;
    rclcpp::Logger mLogger;

    cv::Mat mFanMask;
    cv::Mat mPrevImg;
    std::vector<cv::Point2f> mPrevPts;

    Eigen::Isometry3d mT_b0_bi = Eigen::Isometry3d::Identity();
    // Last accepted sonar motion, replayed (constant velocity) when the flow fit fails.
    Eigen::Isometry3d mLastT_spre_scur = Eigen::Isometry3d::Identity();
    int mConsecutiveFailures = 0;

    // Shuffles the correspondences before RANSAC. OpenCV's RANSAC draws its samples from an
    // internal RNG with a fixed seed (cv::setRNGSeed does not reach it), so shuffling the input
    // is the only way to vary its samples. Seeded randomly at construction, so each run differs.
    std::mt19937 mRng;
};

#endif //SRC_FLOWMOTIONESTIMATOR_H
