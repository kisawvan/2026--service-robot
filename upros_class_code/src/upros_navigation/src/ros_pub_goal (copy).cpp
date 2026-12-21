// ==================== 宏清理（放置在所有 include 之前） ====================
#ifdef size
#undef size
#endif
#ifdef new
#undef new
#endif
#include <new>

// ==================== 标准库头文件 ====================
#include <iostream>
#include <sstream>
#include <vector>
#include <string>
#include <thread>
#include <mutex>
#include <cmath>
#include <queue>
#include <atomic>
#include <chrono>

// ==================== ROS 头文件 ====================
#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf/transform_datatypes.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/String.h>
#include <std_msgs/Int32.h>

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

// 航点结构体（增加yaw）
struct Waypoint
{
    std::string name;
    double x;
    double y;
    double yaw; // 目标朝向（弧度）
};

class NavigationController
{
public:
    // 区域专用弓字形清扫路径声明（只声明，不实现）
    void bowPathForRegion1(); // 区域1专用
    void bowPathForRegion2(); // 区域2专用
    void bowPathForRegion3(); // 区域3专用

    NavigationController(double wait_between = 1.0, double goal_timeout = 20.0)
        : move_base_("move_base", true),
          is_navigating_(false),
          current_x_(0.0),
          current_y_(0.0),
          current_yaw_(0.0),
          wait_between_(wait_between),
          goal_timeout_(goal_timeout),
          key_(""),
          xy_tolerance_(0.15),
          max_retries_(2),
          recovery_attempts_(0),
          detected_tag_id_(-1),
          start_x_(0.0),
          start_y_(0.0),
          start_yaw_(0.0)
    {
        ROS_INFO("Waiting for move_base action server...");
        while (!move_base_.waitForServer(ros::Duration(60)))
        {
            ROS_INFO("Waiting for the move_base action server to come up");
        }
        ROS_INFO("Connected to move_base");

        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);

        // 等待发布者建立连接
        ros::Duration(1.0).sleep();
        ROS_INFO("[INIT] cmd_vel publisher created, subscribers: %d", cmd_vel_pub_.getNumSubscribers());

        odom_sub_ = nh_.subscribe("/odom", 10, &NavigationController::odomCallback, this);
        key_sub_ = nh_.subscribe("key_input", 10, &NavigationController::keyCallback, this);
        trigger_sub_ = nh_.subscribe("auto_slam", 10, &NavigationController::triggerCallback, this);
        apriltag_sub_ = nh_.subscribe("/apriltag_id", 10, &NavigationController::apriltagCallback, this);

        initWaypoints();
        recordStartPosition();
    }

    void initWaypoints()
    {
        // 区域1
        Waypoint wp1;
        wp1.name = "Region 1";
        wp1.x = 1.896;
        wp1.y = 0.57;
        wp1.yaw = -1.5708;
        waypoints_.push_back(wp1);

        // 区域2
        Waypoint wp2;
        wp2.name = "Region 2";
        wp2.x = 1.85;
        wp2.y = 1.78;
        wp2.yaw = 0.0;
        waypoints_.push_back(wp2);

        // 区域3
        Waypoint wp3;
        wp3.name = "Region 3";
        wp3.x = 0.685;
        wp3.y = 1.68;
        wp3.yaw = 1.558;
        waypoints_.push_back(wp3);

        // 区域4
        Waypoint wp4;
        wp4.name = "Region 4";
        wp4.x = 0.02;
        wp4.y = -0.20;
        wp4.yaw = 0.0;
        waypoints_.push_back(wp4);

        // 中心过渡点
        center_point_.name = "Center Point";
        center_point_.x = 1.32;
        center_point_.y = 1.10;
        center_point_.yaw = 0.0;
    }

    void recordStartPosition()
    {
        start_x_ = 0.0;
        start_y_ = 0.0;
        start_yaw_ = 0.0;
        ROS_INFO("[START] Recorded start position: (%.2f, %.2f), yaw: %.2f deg",
                 start_x_, start_y_, start_yaw_ * 180.0 / M_PI);
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
    {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        tf::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        current_yaw_ = tf::getYaw(q);
    }

    void keyCallback(const std_msgs::String::ConstPtr &msg)
    {
        key_ = msg->data;
        ROS_INFO("Received key input: %s", key_.c_str());
    }

    void triggerCallback(const std_msgs::String::ConstPtr &msg)
    {
        ROS_INFO("Received navigation trigger: %s", msg->data.c_str());
        if (!is_navigating_)
        {
            std::thread nav_thread(&NavigationController::startNavigation, this);
            nav_thread.detach();
        }
        else
        {
            ROS_INFO("Navigation is already in progress, ignoring new request");
        }
    }

    void apriltagCallback(const std_msgs::Int32::ConstPtr &msg)
    {
        detected_tag_id_ = msg->data;
        ROS_INFO_THROTTLE(1, "[Apriltag] Detected ID = %d", detected_tag_id_.load());
    }

    double calculateDistance(double x1, double y1, double x2, double y2)
    {
        return sqrt(pow(x2 - x1, 2) + pow(y2 - y1, 2));
    }

    bool isWithinTolerance(const Waypoint &wp)
    {
        double distance = calculateDistance(current_x_, current_y_, wp.x, wp.y);
        return (distance <= xy_tolerance_);
    }

    // 角度归一化到 [-PI, PI]
    double normalizeAngle(double angle)
    {
        while (angle > M_PI)
            angle -= 2.0 * M_PI;
        while (angle < -M_PI)
            angle += 2.0 * M_PI;
        return angle;
    }

    // ==================== 加速版姿态调整 ====================
    bool alignToTargetYaw(double target_yaw, double tolerance_deg = 3.0)
    {
        ROS_INFO("[ALIGN] Current yaw: %.3f rad (%.1f deg), Target yaw: %.3f rad (%.1f deg)",
                 current_yaw_, current_yaw_ * 180.0 / M_PI,
                 target_yaw, target_yaw * 180.0 / M_PI);

        // 去除初始固定等待，仅刷新一次里程计
        ros::spinOnce();

        double yaw_error = normalizeAngle(target_yaw - current_yaw_);
        double tolerance_rad = tolerance_deg * M_PI / 180.0;

        if (fabs(yaw_error) <= tolerance_rad)
        {
            ROS_INFO("[ALIGN] ✓ Yaw already within tolerance (%.3f rad)", fabs(yaw_error));
            return true;
        }

        // 一次主旋转，使用更高角速度 (0.6 rad/s)
        double angle_deg = yaw_error * 180.0 / M_PI;
        ROS_INFO("[ALIGN] Rotating %.1f degrees at 0.6 rad/s", angle_deg);
        rotateRelativeByAngle(angle_deg, 0.6);   // 角速度提升到0.6

        // 缩短稳定等待时间
        ros::Duration(0.1).sleep();
        ros::spinOnce();

        // 再次检查误差
        yaw_error = normalizeAngle(target_yaw - current_yaw_);
        if (fabs(yaw_error) <= tolerance_rad)
        {
            ROS_INFO("[ALIGN] ✓ Yaw aligned successfully (error: %.3f rad)", yaw_error);
            return true;
        }

        // 如果剩余误差较小（例如 <10°），进行一次性快速微调，不再重试完整旋转
        if (fabs(yaw_error) < 10.0 * M_PI / 180.0)
        {
            ROS_INFO("[ALIGN] Fine-tuning remaining error %.1f deg at 0.4 rad/s", yaw_error * 180.0 / M_PI);
            rotateRelativeByAngle(yaw_error * 180.0 / M_PI, 0.4);
            ros::Duration(0.1).sleep();
            ros::spinOnce();

            yaw_error = normalizeAngle(target_yaw - current_yaw_);
            if (fabs(yaw_error) <= tolerance_rad)
            {
                ROS_INFO("[ALIGN] ✓ Yaw fine-tuned successfully");
                return true;
            }
        }

        ROS_WARN("[ALIGN] Final yaw error: %.3f rad (%.1f deg) — continuing anyway", 
                 yaw_error, yaw_error * 180.0 / M_PI);
        return false;
    }

    void clearCostmaps()
    {
        ROS_WARN("Clearing costmaps to recover...");
        system("rosservice call /move_base/clear_costmaps \"{}\"");
        ros::Duration(0.5).sleep();
    }

    void rotateRecovery()
    {
        ROS_WARN("Executing rotate recovery...");
        rotateByTime(0.5, 2.0);
        rotateByTime(-0.5, 1.0);
        ros::Duration(0.5).sleep();
        ros::spinOnce();
    }

    void rotateByTime(double angular_speed, double duration)
    {
        ROS_INFO("[ROTATE_BY_TIME] Rotating at %.2f rad/s for %.2f seconds", angular_speed, duration);
        ROS_INFO("[ROTATE_BY_TIME] Publisher subscribers: %d", cmd_vel_pub_.getNumSubscribers());

        geometry_msgs::Twist twist;
        twist.angular.z = angular_speed;
        ros::Time start_time = ros::Time::now();
        ros::Rate rate(20);
        int count = 0;

        while (ros::ok() && (ros::Time::now() - start_time).toSec() < duration)
        {
            cmd_vel_pub_.publish(twist);
            count++;
            if (count % 10 == 0)
            {
                ROS_INFO("[ROTATE_BY_TIME] Published %d messages, elapsed: %.2f sec",
                         count, (ros::Time::now() - start_time).toSec());
            }
            rate.sleep();
            ros::spinOnce();
        }

        twist.angular.z = 0.0;
        cmd_vel_pub_.publish(twist);
        ROS_INFO("[ROTATE_BY_TIME] Completed, published %d messages", count);
        ros::Duration(0.2).sleep();
        ros::spinOnce();
    }

    void rotateRelativeByAngle(double angle_deg, double angular_speed = 0.4)
    {
        ROS_INFO("========================================");
        ROS_INFO("[ROTATE] ========== STARTING ROTATION ==========");
        ROS_INFO("[ROTATE] Requested angle: %.1f degrees (%.3f rad)", angle_deg, angle_deg * M_PI / 180.0);
        ROS_INFO("[ROTATE] Angular speed: %.2f rad/s (%.1f deg/s)", angular_speed, angular_speed * 180.0 / M_PI);
        ROS_INFO("[ROTATE] Current position: (%.3f, %.3f)", current_x_, current_y_);
        ROS_INFO("[ROTATE] Current yaw BEFORE: %.3f rad (%.1f deg)",
                 current_yaw_, current_yaw_ * 180.0 / M_PI);

        // 计算旋转参数
        double angle_rad = fabs(angle_deg) * M_PI / 180.0;
        double duration = angle_rad / fabs(angular_speed);
        double speed = (angle_deg > 0) ? fabs(angular_speed) : -fabs(angular_speed);

        ROS_INFO("[ROTATE] Calculated duration: %.3f seconds");
        ROS_INFO("[ROTATE] Command angular velocity: %.3f rad/s", speed);

        // 检查发布者状态
        int num_subscribers = cmd_vel_pub_.getNumSubscribers();
        ROS_INFO("[ROTATE] cmd_vel publisher has %d subscriber(s)", num_subscribers);

        if (num_subscribers == 0)
        {
            ROS_WARN("[ROTATE] ⚠ NO SUBSCRIBERS! cmd_vel commands will NOT be received!");
            ROS_WARN("[ROTATE] Check if robot base controller is running and subscribed to /cmd_vel");
        }

        // 创建并发送旋转命令
        geometry_msgs::Twist twist;
        twist.linear.x = 0.0;
        twist.linear.y = 0.0;
        twist.linear.z = 0.0;
        twist.angular.x = 0.0;
        twist.angular.y = 0.0;
        twist.angular.z = speed;

        ros::Time start_time = ros::Time::now();
        ros::Rate rate(20);
        int loop_count = 0;
        double last_print_time = 0;

        ROS_INFO("[ROTATE] Starting rotation loop...");

        while (ros::ok() && (ros::Time::now() - start_time).toSec() < duration)
        {
            cmd_vel_pub_.publish(twist);
            loop_count++;

            double elapsed = (ros::Time::now() - start_time).toSec();

            // 每秒打印一次状态
            if (elapsed - last_print_time >= 1.0)
            {
                ROS_INFO("[ROTATE] Progress: %.1f%%, elapsed: %.2f/%.2f sec, yaw: %.1f deg, messages: %d",
                         (elapsed / duration) * 100, elapsed, duration,
                         current_yaw_ * 180.0 / M_PI, loop_count);
                last_print_time = elapsed;
            }

            rate.sleep();
            ros::spinOnce();
        }

        // 停止旋转
        twist.angular.z = 0.0;
        cmd_vel_pub_.publish(twist);
        ros::Duration(0.5).sleep();
        ros::spinOnce();

        double actual_duration = (ros::Time::now() - start_time).toSec();

        ROS_INFO("[ROTATE] Rotation loop finished");
        ROS_INFO("[ROTATE] Total messages published: %d", loop_count);
        ROS_INFO("[ROTATE] Planned duration: %.3f sec, Actual duration: %.3f sec", duration, actual_duration);
        ROS_INFO("[ROTATE] Current position: (%.3f, %.3f)", current_x_, current_y_);
        ROS_INFO("[ROTATE] Current yaw AFTER: %.3f rad (%.1f deg)",
                 current_yaw_, current_yaw_ * 180.0 / M_PI);

        double yaw_change = (current_yaw_ * 180.0 / M_PI) - ((current_yaw_ - angle_deg * M_PI / 180.0) * 180.0 / M_PI);
        ROS_INFO("[ROTATE] Expected yaw change: %.1f deg", angle_deg);

        ROS_INFO("[ROTATE] ========== ROTATION COMPLETED ==========");
        ROS_INFO("========================================");
    }

    void moveForwardDistance(double distance, double speed)
    {
        ROS_INFO("[MOVE] Starting to move forward %.3f meters at %.2f m/s", distance, speed);
        ROS_INFO("[MOVE] Publisher subscribers: %d", cmd_vel_pub_.getNumSubscribers());

        double start_x = current_x_;
        double start_y = current_y_;
        geometry_msgs::Twist twist;
        twist.linear.x = speed;
        twist.angular.z = 0.0;
        ros::Rate rate(20);
        int count = 0;

        while (ros::ok())
        {
            double moved = calculateDistance(start_x, start_y, current_x_, current_y_);
            if (moved >= distance)
                break;
            cmd_vel_pub_.publish(twist);
            count++;
            rate.sleep();
            ros::spinOnce();
        }

        twist.linear.x = 0.0;
        cmd_vel_pub_.publish(twist);
        ROS_INFO("[MOVE] Completed, published %d messages", count);
        ros::Duration(0.2).sleep();
        ros::spinOnce();
    }

    // 基础导航函数（使用航点中的yaw）
    bool navigateToPointSimple(const Waypoint &wp, const std::string &context)
    {
        ROS_INFO("[%s] Navigating to %s (%.3f, %.3f) yaw=%.3f rad - current: (%.3f, %.3f)",
                 context.c_str(), wp.name.c_str(), wp.x, wp.y, wp.yaw, current_x_, current_y_);
        move_base_msgs::MoveBaseGoal goal;
        goal.target_pose.header.frame_id = "map";
        goal.target_pose.header.stamp = ros::Time::now();
        goal.target_pose.pose.position.x = wp.x;
        goal.target_pose.pose.position.y = wp.y;
        goal.target_pose.pose.position.z = 0.0;
        // 根据yaw设置四元数
        tf::Quaternion q = tf::createQuaternionFromYaw(wp.yaw);
        goal.target_pose.pose.orientation.x = q.x();
        goal.target_pose.pose.orientation.y = q.y();
        goal.target_pose.pose.orientation.z = q.z();
        goal.target_pose.pose.orientation.w = q.w();
        move_base_.sendGoal(goal);
        ros::Time start_time = ros::Time::now();
        ros::Rate check_rate(5);
        bool timed_out = false;
        bool goal_reached = false;
        while (ros::ok() && !timed_out && !goal_reached)
        {
            if ((ros::Time::now() - start_time).toSec() > goal_timeout_)
            {
                timed_out = true;
                break;
            }
            if (isWithinTolerance(wp))
            {
                ROS_INFO("[%s] Within tolerance of %s (distance: %.3f)",
                         context.c_str(), wp.name.c_str(),
                         calculateDistance(current_x_, current_y_, wp.x, wp.y));
                move_base_.cancelGoal();
                goal_reached = true;
                break;
            }
            actionlib::SimpleClientGoalState state = move_base_.getState();
            if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                goal_reached = true;
                break;
            }
            else if (state == actionlib::SimpleClientGoalState::ABORTED ||
                     state == actionlib::SimpleClientGoalState::REJECTED ||
                     state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[%s] move_base goal ended with state: %s",
                         context.c_str(), state.toString().c_str());
                break;
            }
            ros::spinOnce();
            check_rate.sleep();
        }
        if (goal_reached)
        {
            ROS_INFO("[%s] ✓ Reached %s (final position: %.3f, %.3f)",
                     context.c_str(), wp.name.c_str(), current_x_, current_y_);
            return true;
        }
        else
        {
            ROS_WARN("[%s] Failed to reach %s", context.c_str(), wp.name.c_str());
            return false;
        }
    }

    // 新增：导航到点位，但不约束姿态（用于中心点过渡）
    bool navigateToPointNoYaw(const Waypoint &wp, const std::string &context)
    {
        ROS_INFO("[%s] Navigating to %s (%.3f, %.3f) [NO_YAW] - current: (%.3f, %.3f)",
                 context.c_str(), wp.name.c_str(), wp.x, wp.y, current_x_, current_y_);

        move_base_msgs::MoveBaseGoal goal;
        goal.target_pose.header.frame_id = "map";
        goal.target_pose.header.stamp = ros::Time::now();
        goal.target_pose.pose.position.x = wp.x;
        goal.target_pose.pose.position.y = wp.y;
        goal.target_pose.pose.position.z = 0.0;

        // 不约束姿态：使用当前朝向作为目标朝向，减少额外旋转
        tf::Quaternion q = tf::createQuaternionFromYaw(current_yaw_);
        goal.target_pose.pose.orientation.x = q.x();
        goal.target_pose.pose.orientation.y = q.y();
        goal.target_pose.pose.orientation.z = q.z();
        goal.target_pose.pose.orientation.w = q.w();

        move_base_.sendGoal(goal);

        ros::Time start_time = ros::Time::now();
        ros::Rate check_rate(5);
        bool timed_out = false;
        bool goal_reached = false;

        while (ros::ok() && !timed_out && !goal_reached)
        {
            if ((ros::Time::now() - start_time).toSec() > goal_timeout_)
            {
                timed_out = true;
                break;
            }
            if (isWithinTolerance(wp))
            {
                ROS_INFO("[%s] Within tolerance of %s [NO_YAW] (distance: %.3f)",
                         context.c_str(), wp.name.c_str(),
                         calculateDistance(current_x_, current_y_, wp.x, wp.y));
                move_base_.cancelGoal();
                goal_reached = true;
                break;
            }

            actionlib::SimpleClientGoalState state = move_base_.getState();
            if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                goal_reached = true;
                break;
            }
            else if (state == actionlib::SimpleClientGoalState::ABORTED ||
                     state == actionlib::SimpleClientGoalState::REJECTED ||
                     state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[%s] move_base goal ended with state: %s [NO_YAW]",
                         context.c_str(), state.toString().c_str());
                break;
            }

            ros::spinOnce();
            check_rate.sleep();
        }

        if (goal_reached)
        {
            ROS_INFO("[%s] ✓ Reached %s [NO_YAW] (final position: %.3f, %.3f)",
                     context.c_str(), wp.name.c_str(), current_x_, current_y_);
            return true;
        }
        else
        {
            ROS_WARN("[%s] Failed to reach %s [NO_YAW]", context.c_str(), wp.name.c_str());
            return false;
        }
    }

    // 先经过中心点再到目标
    bool navigateViaCenter(const Waypoint &target)
    {
        ROS_INFO("Navigating to center point first, then to %s", target.name.c_str());
        if (!navigateToPointSimple(center_point_, "Center"))
            return false;
        ros::Duration(0.5).sleep();
        return navigateToPointSimple(target, target.name);
    }

    // 新增：先经过中心点（不约束姿态）再到目标
    bool navigateViaCenterNoYaw(const Waypoint &target)
    {
        ROS_INFO("Navigating to center point first [NO_YAW], then to %s", target.name.c_str());
        if (!navigateToPointNoYaw(center_point_, "CenterNoYaw"))
            return false;
        ros::Duration(0.5).sleep();
        return navigateToPointSimple(target, target.name);
    }

    // 带重试机制的导航（使用航点yaw）
    bool navigateToPoint(const Waypoint &wp, int index, int total)
    {
        ROS_INFO("Navigating to %s (%d/%d): x=%.3f y=%.3f yaw=%.3f",
                 wp.name.c_str(), index + 1, total, wp.x, wp.y, wp.yaw);
        recovery_attempts_ = 0;
        for (int retry = 0; retry <= max_retries_; ++retry)
        {
            if (retry > 0)
            {
                ROS_WARN("Retry %d/%d for %s", retry, max_retries_, wp.name.c_str());
                if (retry == 1)
                    clearCostmaps();
                else if (retry == 2)
                {
                    rotateRecovery();
                    clearCostmaps();
                }
            }
            move_base_msgs::MoveBaseGoal goal;
            goal.target_pose.header.frame_id = "map";
            goal.target_pose.header.stamp = ros::Time::now();
            goal.target_pose.pose.position.x = wp.x;
            goal.target_pose.pose.position.y = wp.y;
            goal.target_pose.pose.position.z = 0.0;
            tf::Quaternion q = tf::createQuaternionFromYaw(wp.yaw);
            goal.target_pose.pose.orientation.x = q.x();
            goal.target_pose.pose.orientation.y = q.y();
            goal.target_pose.pose.orientation.z = q.z();
            goal.target_pose.pose.orientation.w = q.w();
            move_base_.sendGoal(goal);
            ros::Time start_time = ros::Time::now();
            ros::Rate check_rate(5);
            bool timed_out = false;
            bool goal_reached = false;
            while (ros::ok() && !timed_out && !goal_reached)
            {
                if ((ros::Time::now() - start_time).toSec() > goal_timeout_)
                {
                    timed_out = true;
                    break;
                }
                if (isWithinTolerance(wp))
                {
                    ROS_INFO("Already within tolerance, accepting as reached");
                    move_base_.cancelGoal();
                    goal_reached = true;
                    break;
                }
                actionlib::SimpleClientGoalState state = move_base_.getState();
                if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
                {
                    goal_reached = true;
                    break;
                }
                else if (state == actionlib::SimpleClientGoalState::ABORTED ||
                         state == actionlib::SimpleClientGoalState::REJECTED ||
                         state == actionlib::SimpleClientGoalState::RECALLED)
                {
                    ROS_WARN("move_base goal ended with state: %s", state.toString().c_str());
                    break;
                }
                ros::spinOnce();
                check_rate.sleep();
            }
            if (goal_reached)
            {
                ROS_INFO("✓ Successfully reached %s (attempt %d)", wp.name.c_str(), retry + 1);
                return true;
            }
            else if (timed_out)
            {
                move_base_.cancelGoal();
                ROS_WARN("Timeout reaching %s (attempt %d)", wp.name.c_str(), retry + 1);
                if (isWithinTolerance(wp))
                {
                    ROS_INFO("Close enough after timeout, accepting position");
                    return true;
                }
            }
            else
            {
                if (isWithinTolerance(wp))
                {
                    ROS_INFO("Goal not officially reached, but within tolerance");
                    return true;
                }
            }
            recovery_attempts_++;
        }
        double final_distance = calculateDistance(current_x_, current_y_, wp.x, wp.y);
        if (final_distance <= xy_tolerance_ * 2.0)
        {
            ROS_WARN("Failed to reach %s precisely, but close enough (%.3fm). Continuing...",
                     wp.name.c_str(), final_distance);
            return true;
        }
        ROS_ERROR("✗ Failed to reach %s after %d retries (distance: %.3fm)",
                  wp.name.c_str(), max_retries_ + 1, final_distance);
        return false;
    }

    // 加速版：旋转速度从0.4提高到0.6
    bool scanAprilTagWithRotation()
    {
        ROS_INFO("[SCAN] Starting AprilTag scan: rotating left 45 degrees...");
        rotateRelativeByAngle(45, 0.6);      // 速度提升到0.6 rad/s
        ros::Duration(1.0).sleep();
        int tag_during_scan = detected_tag_id_.load();
        ROS_INFO("[SCAN] Tag detected during left rotation: %d", tag_during_scan);
        ROS_INFO("[SCAN] Rotating back...");
        rotateRelativeByAngle(-45, 0.6);     // 速度提升到0.6
        ros::Duration(0.5).sleep();
        int tag_after_return = detected_tag_id_.load();
        ROS_INFO("[SCAN] Final tag ID after return: %d", tag_after_return);
        return (tag_during_scan == 1 || tag_during_scan == 3 ||
                tag_after_return == 1 || tag_after_return == 3);
    }

    void startNavigation()
    {
        if (is_navigating_)
        {
            ROS_WARN("Navigation is already in progress, ignoring new request");
            return;
        }
        is_navigating_ = true;
        ROS_INFO("========================================");
        ROS_INFO("  Starting Dynamic Navigation");
        ROS_INFO("  Start position: (%.2f, %.2f), yaw: %.2f deg",
                 start_x_, start_y_, start_yaw_ * 180.0 / M_PI);
        ROS_INFO("  Step 1: Navigate to Region 2");
        ROS_INFO("========================================");

        
        // 导航到区域2（使用其yaw）
        Waypoint wp_region2 = waypoints_[1];
        if (!navigateToPoint(wp_region2, 0, 1))
        {
            ROS_ERROR("Failed to reach Region 2, aborting");
            is_navigating_ = false;
            return;
        }

        ROS_INFO("========================================");
        ROS_INFO("[ALIGN] Region 2 reached - Aligning orientation");
        ROS_INFO("========================================");

        // 区域2姿态确认和调整
        if (!alignToTargetYaw(wp_region2.yaw))
        {
            ROS_WARN("[ALIGN] Region 2 alignment not perfect, but continuing...");
        }

        ros::Duration(0.5).sleep();

        // 扫描二维码
        detected_tag_id_ = -1;
        ROS_INFO("[NAV] Scanning AprilTag at Region 2 (rotate relative left 45°, then return)");
        scanAprilTagWithRotation();

        // 重新对齐到区域2的目标yaw（扫描后可能偏差）
        ROS_INFO("[ALIGN] Realigning to Region 2 yaw after scanning");
        alignToTargetYaw(wp_region2.yaw);

        ROS_INFO("[NAV] Starting bow-shaped path for Region 2");
        bowPathForRegion2(); // 使用区域2专用路径

        int final_tag_id = detected_tag_id_.load();
        ROS_INFO("Bow path finished. Final detected AprilTag ID = %d", final_tag_id);

        // 根据二维码决定后续顺序
        std::vector<int> targets;
        if (final_tag_id == 1)
        {
            ROS_INFO("Detected ID=1, navigation order: Region1 -> Region3 -> Region4");
            targets = {0, 2, 3};
        }
        else if (final_tag_id == 3)
        {
            ROS_INFO("Detected ID=3, navigation order: Region3 -> Region1 -> Center -> Region4");
            targets = {2, 0, -1, 3};
        }
        else
        {
            ROS_WARN("No valid tag detected (ID=%d), using default order: Region1 -> Region3 -> Region4", final_tag_id);
            targets = {0, 2, 3};
        }

        ROS_INFO("[NAV] Target sequence size: %zu", targets.size());
        for (size_t i = 0; i < targets.size(); ++i)
        {
            if (targets[i] == -1)
            {
                ROS_INFO("[NAV]   Target %zu: Center Point", i + 1);
            }
            else
            {
                ROS_INFO("[NAV]   Target %zu: %s (index %d)", i + 1, waypoints_[targets[i]].name.c_str(), targets[i]);
            }
        }

        // 从区域2出发的第一个目标如果是区域1或区域3，则先经过中心过渡点
        bool first_target_processed = false;
        if (!targets.empty())
        {
            int first_idx = targets[0];
            ROS_INFO("[NAV] Processing first target, index=%d", first_idx);

            if (first_idx == 0 || first_idx == 2) // 区域1或区域3
            {
                ROS_INFO("[CENTER] From Region2 to %s, going via center point first",
                         (first_idx == 0 ? "Region1" : "Region3"));

                ROS_INFO("[CENTER] Navigating to center point...");
                if (!navigateToPointSimple(center_point_, "CenterTransition"))
                {
                    ROS_ERROR("Failed to reach center point, aborting transition");
                    is_navigating_ = false;
                    return;
                }
                ROS_INFO("[CENTER] Successfully reached center point");
                ros::Duration(0.5).sleep();

                // 导航到真正的第一个目标
                Waypoint first_wp = waypoints_[first_idx];
                ROS_INFO("[NAV] Now navigating to first target: %s", first_wp.name.c_str());

                if (!navigateToPoint(first_wp, 0, targets.size()))
                {
                    ROS_ERROR("Failed to reach first target %s after center", first_wp.name.c_str());
                    is_navigating_ = false;
                    return;
                }
                first_target_processed = true;

                ROS_INFO("[NAV] ========================================");
                ROS_INFO("[NAV] SUCCESSFULLY REACHED: %s", first_wp.name.c_str());
                ROS_INFO("[NAV] Current position: (%.3f, %.3f), yaw: %.3f rad (%.1f deg)",
                         current_x_, current_y_, current_yaw_, current_yaw_ * 180.0 / M_PI);
                ROS_INFO("[NAV] ========================================");

                // 根据区域执行不同的操作
                if (first_idx == 0) // 区域1
                {
                    ROS_INFO("[REGION1] ========================================");
                    
                    // 姿态确认
                    ROS_INFO("[REGION1] Aligning to target yaw (-90 deg)");
                    if (!alignToTargetYaw(waypoints_[0].yaw))
                    {
                        ROS_WARN("[REGION1] Yaw alignment not perfect, but continuing...");
                    }
                    
                    ROS_INFO("[REGION1] Starting bow-shaped path for Region 1");
                    bowPathForRegion1(); // 使用区域1专用路径

                    ROS_INFO("[REGION1] Region 1 tasks completed");
                    
                    // 返回区域1航点 -> 中心点
                    {
                        Waypoint wp_region1 = waypoints_[0];
                        if (!navigateToPointSimple(wp_region1, "Region1Return"))
                            ROS_WARN("[REGION1] Failed to return to Region1 waypoint (%.2f, %.2f)", wp_region1.x, wp_region1.y);
                        else
                            ROS_INFO("[REGION1] Successfully returned to Region1 waypoint");

                        if (!navigateToPointSimple(center_point_, "CenterAfterRegion1"))
                            ROS_WARN("[REGION1] Failed to navigate to center point after Region1");
                        else
                            ROS_INFO("[REGION1] Successfully reached center point after Region1");
                    }
                    
                    ROS_INFO("[REGION1] ========================================");
                }
                else if (first_idx == 2) // 区域3
                {
                    ros::Duration(0.5).sleep();
                    ROS_INFO("[NAV] Region 3 reached - Starting bow-shaped path");
                    bowPathForRegion3();

                    // 区域3清扫完成后不再返回航点，根据下一个目标决定路径
                    Waypoint wp_region3 = waypoints_[2];
                    if (!navigateToPointSimple(wp_region3, "Region3Return"))
                        ROS_WARN("[REGION3] Failed to return to Region3 waypoint (%.2f, %.2f)", wp_region3.x, wp_region3.y);
                    else
                        ROS_INFO("[REGION3] Successfully returned to Region3 waypoint");

                    // 检查下一个目标是什么
                    if (targets.size() > 1)  // 因为已经移除了第一个，所以下一个是 targets[1]
                    {
                        int next_idx = targets[1];
                        if (next_idx == 0)  // 下一个是区域1
                        {
                            ROS_INFO("[REGION3] Next target is Region 1 - Navigating to center point");
                            if (!navigateToPointSimple(center_point_, "CenterFromRegion3ToRegion1"))
                                ROS_WARN("[REGION3] Failed to navigate to center point");
                            else
                                ROS_INFO("[REGION3] Successfully reached center point, ready for Region 1");
                        }
                        else if (next_idx == 3)  // 下一个是区域4
                        {
                            ROS_INFO("[REGION3] Next target is Region 4 - Will go via center(NO_YAW)");
                        }
                        else
                        {
                            ROS_INFO("[REGION3] Next target is neither Region 1 nor 4, staying at current position");
                        }
                    }
                    else
                    {
                        ROS_INFO("[REGION3] No more targets after Region 3, stopping here");
                    }
                }
                // 移除已经处理过的第一个目标
                targets.erase(targets.begin());
                ROS_INFO("[NAV] First target processed and removed. Remaining targets: %zu", targets.size());
            }
            else
            {
                ROS_INFO("[NAV] First target index=%d is not Region 1 or 3", first_idx);
            }
        }

        // 处理剩余的目标
        ROS_INFO("[NAV] Processing %zu remaining targets", targets.size());
        int prev_idx = -1; // 记录上一个处理的区域索引（用于判断是否从区域3到区域4）
        for (size_t i = 0; i < targets.size(); ++i)
        {
            int idx = targets[i];
            ROS_INFO("[NAV] Processing target %zu/%zu: index=%d", i + 1, targets.size(), idx);

            if (idx == -1)
            {
                ROS_INFO("Special step: navigating to Center Point only");
                if (!navigateToPointSimple(center_point_, "ExtraCenter"))
                    ROS_ERROR("Failed to reach center point");
                ros::Duration(0.5).sleep();
                prev_idx = -1; // 中心点不是区域，重置记录
                continue;
            }

            Waypoint wp = waypoints_[idx];
            ROS_INFO("========================================");
            ROS_INFO("  Navigating to %s", wp.name.c_str());
            ROS_INFO("========================================");

            // 修改点：如果从区域3到区域4，仍然需要经过中心点，但中心点不约束姿态
            bool fromRegion3ToRegion4 = (idx == 3 && prev_idx == 2);
            if (fromRegion3ToRegion4)
            {
                ROS_INFO("[REGION4] From Region3 to Region4 via center(NO_YAW)");
                if (!navigateViaCenterNoYaw(wp))
                {
                    ROS_ERROR("Failed to reach %s via center(NO_YAW)", wp.name.c_str());
                    if (!navigateToPoint(wp, i, targets.size()))
                        ROS_ERROR("Direct navigation to %s also failed", wp.name.c_str());
                }
            }
            else
            {
                // 其他情况仍然经过中心点
                if (!navigateViaCenter(wp))
                {
                    ROS_ERROR("Failed to reach %s via center", wp.name.c_str());
                    if (!navigateToPoint(wp, i, targets.size()))
                        ROS_ERROR("Direct navigation to %s also failed", wp.name.c_str());
                }
            }

            ROS_INFO("[NAV] Reached %s, executing task...", wp.name.c_str());
            ROS_INFO("[NAV] Current position: (%.3f, %.3f), yaw: %.3f rad (%.1f deg)",
                     current_x_, current_y_, current_yaw_, current_yaw_ * 180.0 / M_PI);

            // 根据区域执行不同的操作
            if (idx == 0) // Region 1
            {
                ROS_INFO("[REGION1] ========================================");
                
                // 姿态确认
                ROS_INFO("[REGION1] Aligning to target yaw (-90 deg)");
                if (!alignToTargetYaw(waypoints_[0].yaw))
                {
                    ROS_WARN("[REGION1] Yaw alignment not perfect, but continuing...");
                }

                ROS_INFO("[REGION1] Starting bow-shaped path for Region 1");
                bowPathForRegion1();

                ROS_INFO("[REGION1] Region 1 tasks completed");
                
                // 返回区域1航点 -> 中心点
                {
                    Waypoint wp_region1 = waypoints_[0];
                    if (!navigateToPointSimple(wp_region1, "Region1Return"))
                        ROS_WARN("[REGION1] Failed to return to Region1 waypoint (%.2f, %.2f)", wp_region1.x, wp_region1.y);
                    else
                        ROS_INFO("[REGION1] Successfully returned to Region1 waypoint");

                    if (!navigateToPointSimple(center_point_, "CenterAfterRegion1"))
                        ROS_WARN("[REGION1] Failed to navigate to center point after Region1");
                    else
                        ROS_INFO("[REGION1] Successfully reached center point after Region1");
                }
                
                ROS_INFO("[REGION1] ========================================");
            }
            else if (idx == 2) // Region 3
            {
                ros::Duration(0.5).sleep();
                ROS_INFO("[NAV] Region 3 reached - Starting bow-shaped path");
                bowPathForRegion3();

                // 区域3清扫完成后不再返回航点，根据下一个目标决定路径
                Waypoint wp_region3 = waypoints_[2];
                if (!navigateToPointSimple(wp_region3, "Region3Return"))
                    ROS_WARN("[REGION3] Failed to return to Region3 waypoint (%.2f, %.2f)", wp_region3.x, wp_region3.y);
                else
                    ROS_INFO("[REGION3] Successfully returned to Region3 waypoint");
                
                // 检查是否有下一个目标
                if (i + 1 < targets.size())
                {
                    int next_idx = targets[i + 1];
                    if (next_idx == 0)  // 下一个是区域1 → 前往中心点
                    {
                        ROS_INFO("[REGION3] Next target is Region 1 - Navigating to center point");
                        if (!navigateToPointSimple(center_point_, "CenterFromRegion3ToRegion1"))
                            ROS_WARN("[REGION3] Failed to navigate to center point");
                        else
                            ROS_INFO("[REGION3] Successfully reached center point, ready for Region 1");
                    }
                    else if (next_idx == 3)  // 下一个是区域4
                    {
                        ROS_INFO("[REGION3] Next target is Region 4 - Will go via center(NO_YAW)");
                    }
                    else
                    {
                        ROS_INFO("[REGION3] Next target (%d) - no special transition needed", next_idx);
                    }
                }
                else
                {
                    ROS_INFO("[REGION3] No more targets after Region 3, stopping here");
                }
            }
            else if (idx == 3) // Region 4
            {
                ROS_INFO("========================================");
                ROS_INFO("[ALIGN] Region 4 reached - Aligning orientation");
                ROS_INFO("========================================");

                if (!alignToTargetYaw(wp.yaw))
                {
                    ROS_WARN("[ALIGN] Region 4 alignment not perfect, but continuing...");
                }

                ROS_INFO("Arrived at final Region 4");
                ROS_INFO("[START] Start position was: (%.2f, %.2f), yaw: %.2f deg",
                         start_x_, start_y_, start_yaw_ * 180.0 / M_PI);
                ROS_INFO("[FINAL] Final position: (%.2f, %.2f), yaw: %.2f deg",
                         current_x_, current_y_, current_yaw_ * 180.0 / M_PI);
            }

            // 更新上一个区域索引
            prev_idx = idx;

            if (i < targets.size() - 1)
            {
                ROS_INFO("Waiting %.1f seconds...", wait_between_);
                ros::Duration(wait_between_).sleep();
            }
        }

        ROS_INFO("========================================");
        ROS_INFO("  Navigation Complete!");
        ROS_INFO("  Start position: (%.2f, %.2f), yaw: %.2f deg",
                 start_x_, start_y_, start_yaw_ * 180.0 / M_PI);
        ROS_INFO("  Final position: (%.2f, %.2f), yaw: %.2f deg",
                 current_x_, current_y_, current_yaw_ * 180.0 / M_PI);
        ROS_INFO("========================================");
        cmd_vel_pub_.publish(geometry_msgs::Twist());
        is_navigating_ = false;
    }

private:
    ros::NodeHandle nh_;
    MoveBaseClient move_base_;
    ros::Publisher cmd_vel_pub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber key_sub_;
    ros::Subscriber trigger_sub_;
    ros::Subscriber apriltag_sub_;
    std::vector<Waypoint> waypoints_;
    Waypoint center_point_;
    bool is_navigating_;
    std::string key_;
    double current_x_, current_y_, current_yaw_;
    double wait_between_, goal_timeout_, xy_tolerance_;
    int max_retries_, recovery_attempts_;
    std::atomic<int> detected_tag_id_;
    double start_x_, start_y_, start_yaw_;
};

// 区域1专用弓字形清扫路径实现（角度已修改）
void NavigationController::bowPathForRegion1()
{
    ROS_INFO("[BOWPATH_REGION1] Start bow-shaped path for Region 1 (custom)");
    double speed = 0.2;
    moveForwardDistance(0.53, speed);
    rotateRelativeByAngle(100, 0.6);   // 原105° → 100°
    moveForwardDistance(0.15, speed);
    rotateRelativeByAngle(110, 0.6);   // 原105° → 100°
    moveForwardDistance(0.53, speed);
    rotateRelativeByAngle(-108, 0.6);  // 原-110° → -105°
    moveForwardDistance(0.18, speed);
    rotateRelativeByAngle(-105, 0.6);  // 第二处右转
    moveForwardDistance(0.55, speed);
    ROS_INFO("[BOWPATH_REGION1] Bow-shaped path for Region 1 finished");
}

// 区域2专用弓字形清扫路径实现
void NavigationController::bowPathForRegion2()
{
    ROS_INFO("[BOWPATH_REGION2] Start bow-shaped path for Region 2");
    double speed = 0.2;
    moveForwardDistance(0.52, speed);
    rotateRelativeByAngle(100, 0.6);
    moveForwardDistance(0.2, speed);
    rotateRelativeByAngle(105, 0.6);
    moveForwardDistance(0.58, speed);
    rotateRelativeByAngle(-110, 0.6);
    moveForwardDistance(0.18, speed);
    rotateRelativeByAngle(-96, 0.6);
    moveForwardDistance(0.50, speed);
    ROS_INFO("[BOWPATH_REGION2] Bow-shaped path for Region 2 finished");
}

// 区域3专用弓字形清扫路径实现
void NavigationController::bowPathForRegion3()
{
    ROS_INFO("[BOWPATH_REGION3] Start bow-shaped path for Region 3 (custom)");
    double speed = 0.2;
    moveForwardDistance(0.52, speed);
    rotateRelativeByAngle(100, 0.6);
    moveForwardDistance(0.21, speed);
    rotateRelativeByAngle(97, 0.6);
    moveForwardDistance(0.55, speed);
    rotateRelativeByAngle(-100, 0.6);
    moveForwardDistance(0.18, speed);
    rotateRelativeByAngle(-102, 0.6);
    moveForwardDistance(0.50, speed);
    ROS_INFO("[BOWPATH_REGION3] Bow-shaped path for Region 3 finished");
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "navigation_demo");
    ros::NodeHandle nh;
    double wait_between = nh.param("wait_between_seconds", 1.0);
    double goal_timeout = nh.param("goal_timeout", 20.0);
    NavigationController controller(wait_between, goal_timeout);
    ROS_INFO("Navigation node started, waiting for trigger signal...");
    ros::spin();
    return 0;
}