//
// Created by da on 03/08/23.
//

#ifndef SRC_SYSTEM_H
#define SRC_SYSTEM_H

#include<string>
#include <thread>
#include <deque>
#include <functional>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/synchronizer.hpp>
#include <message_filters/sync_policies/exact_time.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <image_transport/subscriber_filter.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

using namespace std;

class Track;
class LocalMapping;
class FlowMotionEstimator;
class System
{
public:
    System(rclcpp::Node::SharedPtr ros_node, const string &strSettingFile);

    void frameLoad(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg,
                   const geometry_msgs::msg::PoseStamped::ConstSharedPtr &odom_msg);

    // Used when UseExternalOdometry is 0: the motion prior comes from optical flow.
    void frameLoadNoOdom(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg);

    void frameLoad2(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg,
                    const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg);

    void ExtracPointCloud(const cv::Mat &img, double timestamp, double theta, double tx, double ty,
                          double scale);
    void BroadcastTF(const Eigen::Isometry3d &T_c0_cj_orb,
                             const rclcpp::Time &stamp,
                             const string &id,
                             const string &child_id);
    void Save();

    void runRos();

private:
    // Shared by frameLoad and frameLoadNoOdom once the body pose prior T_b0_bi is known.
    void processFrame(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg, const cv::Mat &down,
                      const Eigen::Isometry3d &T_b0_bi);
    cv::Mat downsample(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg) const;

    // AlignOutputsToGroundTruth: frames are held back until the ground-truth
    // pose at the first frame's time is known, so every output can be anchored
    // to it. Returns true if the frame was deferred (retry runs it later).
    bool deferUntilAnchored(const builtin_interfaces::msg::Time &stamp, std::function<void()> retry);
    void groundTruthCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
    void tryResolveAnchor();

    string mSonarTopic;
    string mOdomTopic;
    double mRange;
    double mGradientThreshold;
    int mPyramidLayer;
    double mFOV;
    bool mUseExternalOdometry = true;
    // Swap x and y of external odometry positions (original ROS 1 Aracati bag convention).
    bool mSwapOdomXY = true;
    bool mAlignOutputsToGT = false;
    string mGroundTruthTopic;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr mGroundTruthSub;
    deque<pair<double, Eigen::Isometry3d>> mGroundTruth;
    deque<pair<double, std::function<void()>>> mPendingFrames;
    bool mAnchorResolved = false;
    // First frame's body pose in the output frame; identity unless aligned to ground truth.
    Eigen::Isometry3d mT_out_b0 = Eigen::Isometry3d::Identity();
    shared_ptr<FlowMotionEstimator> mpFlowEstimator;

    //odometry initial pose
    Eigen::Isometry3d mT_bw_b0;
    //extrinsic parameter sonar to body
    Eigen::Isometry3d mT_b_s;
    map<double, Eigen::Isometry3d> mOdom_Path;
    shared_ptr<Track> mpTracker;
    shared_ptr<LocalMapping> mpLocalMaper;
    shared_ptr<thread> mptLocalMaper;
    rclcpp::Node::SharedPtr mNode;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mSonarPosePub;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr mOdomPub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mPointCloudPub;
    tf2_ros::TransformBroadcaster m_tb;
    // ros::Publisher mOdomPub;
};


#endif //SRC_SYSTEM_H
