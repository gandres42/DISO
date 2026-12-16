//
// Created by da on 03/08/23.
//

#include "System.h"
#include "Frame.h"
#include "Track.h"
#include "LocalMapping.h"
#include "FlowMotionEstimator.h"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <opencv2/core/core.hpp>
#include <opencv2/core/eigen.hpp>
#include <thread>
#include <fstream>

System::System(rclcpp::Node::SharedPtr ros_node, const string &strSettingFile) : mNode(ros_node), m_tb(*ros_node)
{
    cv::FileStorage fsSettings(strSettingFile.c_str(), cv::FileStorage::READ);
    if (!fsSettings.isOpened()) {
        RCLCPP_ERROR_STREAM(mNode->get_logger(), "Failed to open settings file at: " << strSettingFile << endl);
        exit(-1);
    }

    mSonarTopic = (string) fsSettings["SonarTopic"];
    mOdomTopic = (string) fsSettings["OdomTopic"];
    mRange = (double) fsSettings["Range"];
    mGradientThreshold = (double) fsSettings["GradientThreshold"];
    mPyramidLayer = (int) fsSettings["PyramidLayer"];
    mFOV = ((double) fsSettings["FOV"] / 180) * M_PI;
    int loss_threshold = (int) fsSettings["LossThreshold"];
    double gradient_inlier_threshold = (double) fsSettings["GradientInlierThreshold"];

    // Optional keys: missing ones keep the original behaviour (external odometry).
    auto read_or = [&fsSettings](const string &key, double fallback) {
        cv::FileNode n = fsSettings[key];
        return n.empty() ? fallback : (double) n;
    };
    mUseExternalOdometry = read_or("UseExternalOdometry", 1) != 0;
    FlowMotionEstimator::Params flow_params;
    flow_params.max_features = (int) read_or("FlowMaxFeatures", flow_params.max_features);
    flow_params.min_inliers = (int) read_or("FlowMinInliers", flow_params.min_inliers);
    flow_params.ransac_threshold = read_or("FlowRansacThreshold", flow_params.ransac_threshold);
    flow_params.range = mRange;
    flow_params.fov = mFOV;
    double flow_prior_weight = read_or("FlowPriorWeight", 1.0);

    cv::FileNode node = fsSettings["Tbs"];
    cv::Mat Tbs;
    mT_b_s = Eigen::Isometry3d::Identity();
    if (!node.empty()) {
        Tbs = node.mat();
        if (Tbs.rows != 4 || Tbs.cols != 4) {
            RCLCPP_ERROR_STREAM(mNode->get_logger(), "Tbs matrix have to be a 4x4 transformation matrix");
            exit(-1);
        }
    }
    else {
        RCLCPP_ERROR_STREAM(mNode->get_logger(), "Tbs matrix doesn't exist");
        exit(-1);
    }
    cv::cv2eigen(Tbs, mT_b_s.matrix());

    RCLCPP_INFO_STREAM(mNode->get_logger(), "SonarTopic: " << mSonarTopic << endl);
    RCLCPP_INFO_STREAM(mNode->get_logger(), "UseExternalOdometry: " << mUseExternalOdometry << endl);
    if (mUseExternalOdometry) {
        RCLCPP_INFO_STREAM(mNode->get_logger(), "OdomTopic: " << mOdomTopic << endl);
    }
    else {
        RCLCPP_INFO_STREAM(mNode->get_logger(), "FlowMaxFeatures: " << flow_params.max_features << endl);
        RCLCPP_INFO_STREAM(mNode->get_logger(), "FlowMinInliers: " << flow_params.min_inliers << endl);
        RCLCPP_INFO_STREAM(mNode->get_logger(), "FlowRansacThreshold: " << flow_params.ransac_threshold << endl);
        RCLCPP_INFO_STREAM(mNode->get_logger(), "FlowPriorWeight: " << flow_prior_weight << endl);
    }
    RCLCPP_INFO_STREAM(mNode->get_logger(), "Range: " << mRange << endl);
    RCLCPP_INFO_STREAM(mNode->get_logger(), "GradientThreshold: " << mGradientThreshold << endl);
    RCLCPP_INFO_STREAM(mNode->get_logger(), "PyramidLayer: " << mPyramidLayer << endl);
    RCLCPP_INFO_STREAM(mNode->get_logger(), "FOV: " << 180 * mFOV / M_PI << endl);
    RCLCPP_INFO_STREAM(mNode->get_logger(), "LossThreshold: " << loss_threshold << endl);
    RCLCPP_INFO_STREAM(mNode->get_logger(), "GradientInlierThreshold: " << gradient_inlier_threshold << endl);
    RCLCPP_INFO_STREAM(mNode->get_logger(), "Tbs: \n" << fixed << setprecision(9) << Tbs << endl);


    mpTracker = make_shared<Track>(mNode, mRange, mFOV, mPyramidLayer, loss_threshold,
                                   gradient_inlier_threshold, mT_b_s);
    shared_ptr<TrackState> track_state = make_shared<TrackUpToDate>(mpTracker);
    mpTracker->SetState(track_state);

    mpLocalMaper = make_shared<LocalMapping>(mNode, mpTracker);
    mpTracker->SetLocalMaper(mpLocalMaper);

    if (!mUseExternalOdometry) {
        mpFlowEstimator = make_shared<FlowMotionEstimator>(flow_params, mT_b_s, mNode->get_logger());
        // Set before the mapping thread starts reading it.
        mpLocalMaper->SetOdomPriorWeight(flow_prior_weight);
    }

    //start new thread
    mptLocalMaper = make_shared<thread>(&LocalMapping::Run, mpLocalMaper);

    mT_bw_b0 = Eigen::Isometry3d::Identity();
    // mOdom_Path.reserve(10000);

    mSonarPosePub = mNode->create_publisher<geometry_msgs::msg::PoseStamped>("/direct_sonar/pose_draw", 10);
    mOdomPub = mNode->create_publisher<nav_msgs::msg::Odometry>("/direct_sonar/odom_test", 1000);


    mPointCloudPub = mNode->create_publisher<sensor_msgs::msg::PointCloud2>("/direct_sonar/point_cloud", 1);


}

void System::frameLoad(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg,
                       const geometry_msgs::msg::PoseStamped::ConstSharedPtr &odom_msg)
{
    Eigen::Vector3d t(odom_msg->pose.position.y, odom_msg->pose.position.x, odom_msg->pose.position.z);
    Eigen::Quaterniond q(odom_msg->pose.orientation.w, odom_msg->pose.orientation.x,
                         odom_msg->pose.orientation.y, odom_msg->pose.orientation.z);
    Eigen::Isometry3d I = Eigen::Isometry3d::Identity();
    if (mT_bw_b0.matrix() == I.matrix()) {
        mT_bw_b0.setIdentity();
        mT_bw_b0.rotate(q);
        mT_bw_b0.pretranslate(t);
        mpLocalMaper->mT_bw_b0 = mT_bw_b0;
        // return;
    }
    Eigen::Isometry3d T_bw_bi = Eigen::Isometry3d::Identity();
    Eigen::AngleAxisd a(q);
    T_bw_bi.rotate(q);
    T_bw_bi.pretranslate(t);
    Eigen::Isometry3d T_b0_bi = mT_bw_b0.inverse() * T_bw_bi;
    processFrame(image_msg, downsample(image_msg), T_b0_bi);
}

void System::frameLoadNoOdom(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg)
{
    // No world frame without external odometry: the first frame is the origin
    // (mT_bw_b0 stays identity) and the prior is chained from optical flow.
    cv::Mat down = downsample(image_msg);
    cv::Mat gray;
    cv::cvtColor(down, gray, cv::COLOR_BGR2GRAY);
    Eigen::Isometry3d T_b0_bi = mpFlowEstimator->Update(gray);
    processFrame(image_msg, down, T_b0_bi);
}

cv::Mat System::downsample(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg) const
{
    cv::Mat img = cv_bridge::toCvShare(image_msg, "bgr8")->image;
    cv::Mat down;
    cv::pyrDown(img, down, cv::Size(img.cols / 2, img.rows / 2));
    return down;
}

void System::processFrame(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg, const cv::Mat &down,
                          const Eigen::Isometry3d &T_b0_bi)
{
    double time = rclcpp::Time(image_msg->header.stamp).seconds();
    mOdom_Path.insert(make_pair(time, T_b0_bi));
    Save();

    // Frame f(down, image_msg->header.stamp.toSec(), mRange, mFOV, mPyramidLayer, mGradientThreshold);
    Frame f(down, rclcpp::Time(image_msg->header.stamp).seconds(), mRange, mFOV, T_b0_bi, mPyramidLayer,
            mGradientThreshold);
    ExtracPointCloud(down, time, f.mTheta, f.mTx, f.mTy, f.mScale);
    nav_msgs::msg::Odometry odom_test;
    Eigen::Quaterniond q(T_b0_bi.rotation());
    Eigen::Vector3d t = T_b0_bi.translation();
    odom_test.header.stamp = image_msg->header.stamp;
    odom_test.header.frame_id = "odom";
    odom_test.child_frame_id = "base_link";
    odom_test.pose.pose.position.x = t.x();
    odom_test.pose.pose.position.y = t.y();
    odom_test.pose.pose.position.z = t.z();
    odom_test.pose.pose.orientation.x = q.x();
    odom_test.pose.pose.orientation.y = q.y();
    odom_test.pose.pose.orientation.z = q.z();
    odom_test.pose.pose.orientation.w = q.w();
    mOdomPub->publish(odom_test);
    BroadcastTF(T_b0_bi,image_msg->header.stamp,"odom","base_link");
    // mTracker->TrackFrame2Frame(f);
    Eigen::Isometry3d T_s0_si = mpTracker->TrackFrame(f);

    Eigen::Isometry3d T_bw_bi_sonar = mT_bw_b0 * mT_b_s * T_s0_si * mT_b_s.inverse();

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = mNode->now();
    pose.header.frame_id = "map";
    pose.pose.position.x = T_bw_bi_sonar.translation().x();
    pose.pose.position.y = T_bw_bi_sonar.translation().y();
    pose.pose.position.z = T_bw_bi_sonar.translation().z();
    q= Eigen::Quaterniond(T_bw_bi_sonar.rotation());
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    mSonarPosePub->publish(pose);

}

void System::runRos()
{
    image_transport::SubscriberFilter image_sub;
    image_sub.subscribe(*mNode, mSonarTopic, "compressed", rclcpp::QoS(100));

    if (!mUseExternalOdometry) {
        // Images only: the motion prior comes from FlowMotionEstimator.
        image_sub.registerCallback(std::bind(&System::frameLoadNoOdom, this, std::placeholders::_1));
        rclcpp::spin(mNode);
        return;
    }

    message_filters::Subscriber<geometry_msgs::msg::PoseStamped> odom_sub(mNode, mOdomTopic, rclcpp::QoS(100));
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, geometry_msgs::msg::PoseStamped> MySyncPolicy;
    message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(10), image_sub, odom_sub);
    sync.registerCallback(std::bind(&System::frameLoad, this, std::placeholders::_1, std::placeholders::_2));



    // image_transport::SubscriberFilter image_sub2(it, mSonarTopic, 100);
    // message_filters::Subscriber<nav_msgs::Odometry> odom_sub2(nh, mOdomTopic, 100);
    // typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, nav_msgs::Odometry> MySyncPolicy2;
    // message_filters::Synchronizer<MySyncPolicy2> sync2(MySyncPolicy2(10), image_sub2, odom_sub2);
    // sync2.registerCallback(boost::bind(&System::frameLoad2, this, _1, _2));
    rclcpp::spin(mNode);
}

void System::frameLoad2(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg,
                        const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
{
    cv::Mat img = cv_bridge::toCvShare(image_msg, "bgr8")->image;
    Eigen::Vector3d t(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y,
                      odom_msg->pose.pose.position.z);
    Eigen::Quaterniond q(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
                         odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z);
    double time = rclcpp::Time(image_msg->header.stamp).seconds();
    Eigen::Isometry3d I = Eigen::Isometry3d::Identity();
    if (mT_bw_b0.matrix() == I.matrix()) {
        mT_bw_b0.setIdentity();
        mT_bw_b0.rotate(q);
        mT_bw_b0.pretranslate(t);
        // return;
    }
    Eigen::Isometry3d T_bw_bi = Eigen::Isometry3d::Identity();
    Eigen::AngleAxisd a(q);
    T_bw_bi.rotate(q);
    T_bw_bi.pretranslate(t);
    Eigen::Isometry3d T_b0_bi = mT_bw_b0.inverse() * T_bw_bi;
    mOdom_Path.insert(make_pair(time, T_b0_bi));
    Save();
    Frame f(img, rclcpp::Time(image_msg->header.stamp).seconds(), mRange, mFOV, mPyramidLayer, mGradientThreshold);
    // mTracker->TrackFrame2Frame(f);
    mpTracker->TrackFrame(f);
}

void System::Save()
{
    std::ofstream outfile;
    outfile.open(
            "/home/da/project/ros/direct_sonar_ws/src/direct_sonar_odometry/evaluation/stamped_groundtruth_gt.txt",
            std::ios_base::out);
    outfile << "#timestamp tx ty tz qx qy qz qw" << endl;
    for (auto time_pose: mOdom_Path) {
        Eigen::Isometry3d T_b0_bi = time_pose.second;
        Eigen::Isometry3d T_s0_si = mT_b_s.inverse() * T_b0_bi * mT_b_s;
        // Eigen::Vector3d t = T_s0_si.translation();
        // Eigen::Quaterniond q(T_s0_si.rotation());
        Eigen::Vector3d t = T_b0_bi.translation();
        Eigen::Quaterniond q(T_b0_bi.rotation());
        outfile << fixed << setprecision(12) << time_pose.first << " " << t.x() << " " << t.y() << " " << t.z()
                << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << endl;
    }
    outfile.close();

}

void System::ExtracPointCloud(const cv::Mat &img, double timestamp, double theta, double tx, double ty,
                              double scale)
{
    cv::Mat gray = img.clone();
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    // Set the intensity threshold
    int threshold = 200; // Change this as required

    // To store points whose intensity is greater than threshold
    std::vector<cv::Point> points;

    // Find points that are greater than threshold
    cv::Mat mask = gray > threshold; // This creates a binary mask
    cv::findNonZero(mask, points);

    // pcl::PointCloud<pcl::PointXYZ> cloud;
    // for (auto p: points) {
    //     Eigen::Vector2d p_pixel(p.x, p.y);
    //     Eigen::Vector3d p_3d = sonar2Dto3D(p_pixel, theta, tx, ty, scale);
    //     pcl::PointXYZ point;
    //     point.x = p_3d(0);
    //     point.y = p_3d(1);
    //     point.z = p_3d(2);
    //
    //     cloud.points.push_back(point);
    //
    // }
    // ROS_INFO_STREAM("PointCloud Size: "<<cloud.points.size());
    // sensor_msgs::PointCloud2 pc_msg;
    // pcl::toROSMsg(cloud, pc_msg);
    // pc_msg.header.frame_id = "base_link";
    // ros::Time time;
    // time.fromSec(timestamp);
    // pc_msg.header.stamp = time;
    // mPointCloudPub.publish(pc_msg);


}

void System::BroadcastTF(const Eigen::Isometry3d &T_c0_cj_orb,
                              const rclcpp::Time &stamp,
                              const string &id,
                              const string &child_id)
{
    Eigen::Quaterniond rotation_q(T_c0_cj_orb.rotation());
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = id;
    transform.child_frame_id = child_id;
    transform.transform.translation.x = T_c0_cj_orb.translation().x();
    transform.transform.translation.y = T_c0_cj_orb.translation().y();
    transform.transform.translation.z = T_c0_cj_orb.translation().z();
    transform.transform.rotation.x = rotation_q.x();
    transform.transform.rotation.y = rotation_q.y();
    transform.transform.rotation.z = rotation_q.z();
    transform.transform.rotation.w = rotation_q.w();
    m_tb.sendTransform(transform);
}
