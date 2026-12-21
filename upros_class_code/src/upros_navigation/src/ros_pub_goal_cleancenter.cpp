#ifdef size
#undef size
#endif

#ifdef new
#undef new
#endif

#include <new>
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
#include <cstdlib>
#include <algorithm>

#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf/transform_datatypes.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/String.h>
#include <std_msgs/Int32.h>
#include <std_srvs/Empty.h>

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

#define NAV_REVERSE_SPEED 3.0
#define NAV_REVERSE_ACC 2.0

#define NAV_ALIGN_KP 4.5
#define NAV_ALIGN_KD 0.20
#define NAV_ALIGN_MAX_W 1.6
#define NAV_ALIGN_MIN_W 0.35

#define NAV_ROTATE_RECOVERY_W 1.0
#define NAV_ROTATE_RECOVERY_T1 1.0
#define NAV_ROTATE_RECOVERY_T2 0.5

struct Waypoint
{
    std::string name;
    double x;
    double y;
    double yaw;
};

class NavigationController
{
public:
    NavigationController(double wait_between = 0.01, double goal_timeout = 15.0)
        : move_base_("move_base", true),
          is_navigating_(false),
          current_x_(0.0),
          current_y_(0.0),
          current_yaw_(0.0),
          wait_between_(wait_between),
          goal_timeout_(goal_timeout),
          key_(""),
          xy_tolerance_(0.12),
          pass_tolerance_(0.45),
          max_retries_(2),
          recovery_attempts_(0),
          detected_tag_id_(-1),
          start_x_(0.0),
          start_y_(0.0),
          start_yaw_(0.0),
          reverse_param_modified_(false),
          backup_min_vel_x_(0.0),
          backup_escape_vel_(-0.1),
          backup_traj_min_vel_x_(0.0),
          backup_dwa_max_vel_x_(0.35),
          backup_dwa_max_trans_vel_(0.35),
          backup_dwa_acc_lim_x_(0.8),
          backup_traj_max_vel_x_(0.35),
          backup_traj_acc_lim_x_(0.8),
          backup_teb_max_vel_x_(0.4),
          backup_teb_acc_lim_x_(0.8),
          backup_teb_max_vel_x_backwards_(0.2),
          backup_teb_allow_backward_motion_(false)
    {
        ROS_INFO("Waiting for move_base action server...");

        while (ros::ok() && !move_base_.waitForServer(ros::Duration(5.0)))
        {
            ROS_INFO("Waiting for the move_base action server to come up");
        }

        ROS_INFO("Connected to move_base");

        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
        clear_costmap_client_ = nh_.serviceClient<std_srvs::Empty>("/move_base/clear_costmaps");

        odom_sub_ = nh_.subscribe("/odom", 20, &NavigationController::odomCallback, this);
        key_sub_ = nh_.subscribe("key_input", 10, &NavigationController::keyCallback, this);
        trigger_sub_ = nh_.subscribe("auto_slam", 10, &NavigationController::triggerCallback, this);
        apriltag_sub_ = nh_.subscribe("/apriltag_id", 10, &NavigationController::apriltagCallback, this);

        initWaypoints();
        initRegionPathPoints();
        initNewRegionPaths();
        recordStartPosition();

        ROS_INFO("NavigationController initialized");
    }

    void initWaypoints()
    {
        waypoints_.clear();

        waypoints_.push_back({"Region 1", 2.435, 0.04, -1.558});
        waypoints_.push_back({"Region 2", 1.85, 1.84, 0.0});
        waypoints_.push_back({"Region 3", 0.191, 1.62, 1.516});
        waypoints_.push_back({"Region 4", 0.04, -0.15, 0.0});
        waypoints_.push_back({"Final WP5", 0.04, -0.15, 1.5708});

        center_point_ = {"Center Point", 1.835, 2.23, 0.0};
        center_point_yaw_minus_pi_ = {"Center Point Yaw -Pi", 1.835, 2.23, -M_PI};
        r1_middle = {"r1 middle", 2.22, 0.38, -2.17};
        start_to_r2_extra_point_ = {"Start To R2 Extra Point", 0.5, 2.1, 0.0};
        mid_center_to_r1_ = {"Mid Center to R1", 2.62, 1.12, -1.57};
        mid_center_to_r3_ = {"Mid Center to R3", 1.35, 2.45, 0.0};
        r3_clean5_point_ = {"R3 Clean5 Pass", 0.629, 2.279, 0.0};
        region3_entry_ = {"Region3 Entry", 0.585, 1.572, 1.516};
        r1_return_point_ = {"R1 Return Point", 2.45, 0.62, -2.17};
        region2_entry_point_ = {"Region2_BowPath_Entry", 2.353, 2.2348, 0.0};
        back = {"back", 0.178, 1.1, 1.516};
    }

    void initRegionPathPoints()
    {
        region1_path_points_.clear();
        region2_path_points_.clear();

        auto mk = [](const std::string &name, double x, double y, double yaw)
        {
            return Waypoint{name, x, y, yaw};
        };

        double y1 = waypoints_[0].yaw;

        region1_path_points_.push_back(mk("R1_P2", 2.22, 0.65, y1));
        region1_path_points_.push_back(mk("R1_P3", 2.227, 0.07, y1));
        region1_path_points_.push_back(mk("R1_P4", 2.008, 0.65, y1));
        region1_path_points_.push_back(mk("R1_P5", 2.008, 0.029, y1));

        double y2 = waypoints_[1].yaw;

        region2_path_points_.push_back(mk("R2_P1", 2.353, 2.2348, y2));
        region2_path_points_.push_back(mk("R2_P2", 1.90, 2.12, y2));
        region2_path_points_.push_back(mk("R2_P3", 2.353, 2.12, y2));
        region2_path_points_.push_back(mk("R2_P5", 1.90, 1.87, y2));
        region2_path_points_.push_back(mk("R2_P4", 2.37, 1.87, y2));

        region2_entry_point_ = region2_path_points_[0];
        region2_entry_point_.name = "Region2_BowPath_Entry";
        region2_entry_point_.x = 1.85;
        region2_entry_point_.y = 2.3;
        region2_entry_point_.yaw = -0.75;
    }

    void initNewRegionPaths()
    {
        new_region3_clean_points_.clear();

        auto mk = [](const std::string &name, double x, double y, double yaw)
        {
            return Waypoint{name, x, y, yaw};
        };

        double y3 = 1.55;

        new_region3_clean_points_.push_back(mk("R3_Clean1", 0.215, 2.268, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean2", 0.395, 1.565, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean3", 0.437, 2.283, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean4", 0.6, 1.562, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean5", 0.629, 2.279, y3));
    }

    void recordStartPosition()
    {
        start_x_ = 0.0;
        start_y_ = 0.0;
        start_yaw_ = 0.0;
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
    {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        tf::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w
        );

        current_yaw_ = tf::getYaw(q);
    }

    void keyCallback(const std_msgs::String::ConstPtr &msg)
    {
        key_ = msg->data;
    }

    void triggerCallback(const std_msgs::String::ConstPtr &msg)
    {
        ROS_INFO("Received navigation trigger: %s", msg->data.c_str());

        bool expected = false;

        if (is_navigating_.compare_exchange_strong(expected, true))
        {
            std::thread nav_thread(&NavigationController::startNavigation, this);
            nav_thread.detach();
        }
        else
        {
            ROS_WARN("Navigation is already running");
        }
    }

    void apriltagCallback(const std_msgs::Int32::ConstPtr &msg)
    {
        detected_tag_id_ = msg->data;
        ROS_INFO_THROTTLE(1.0, "[Apriltag] Detected ID = %d", detected_tag_id_.load());
    }

    double calculateDistance(double x1, double y1, double x2, double y2)
    {
        return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
    }

    bool isWithinTolerance(const Waypoint &wp)
    {
        return calculateDistance(current_x_, current_y_, wp.x, wp.y) <= xy_tolerance_;
    }

    bool isWithinPassTolerance(const Waypoint &wp)
    {
        return calculateDistance(current_x_, current_y_, wp.x, wp.y) <= pass_tolerance_;
    }

    double normalizeAngle(double angle)
    {
        while (angle > M_PI)
        {
            angle -= 2.0 * M_PI;
        }

        while (angle < -M_PI)
        {
            angle += 2.0 * M_PI;
        }

        return angle;
    }

    double clamp(double value, double min_value, double max_value)
    {
        return std::max(min_value, std::min(max_value, value));
    }

    void publishDirectCmdVel(const geometry_msgs::Twist &twist)
    {
        cmd_vel_pub_.publish(twist);
    }

    void stopRobot()
    {
        geometry_msgs::Twist stop_twist;
        publishDirectCmdVel(stop_twist);
    }

    void sendMoveBaseGoalNoWait(const Waypoint &wp)
    {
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
    }

    bool alignToTargetYaw(double target_yaw, double tolerance_deg = 3.0)
    {
        const double kp = NAV_ALIGN_KP;
        const double kd = NAV_ALIGN_KD;
        const double max_w = NAV_ALIGN_MAX_W;
        const double min_w = NAV_ALIGN_MIN_W;
        const double tolerance_rad = tolerance_deg * M_PI / 180.0;

        ros::spinOnce();

        double initial_error = normalizeAngle(target_yaw - current_yaw_);
        double timeout = std::max(0.5, std::fabs(initial_error) / 1.6 + 0.3);

        ros::Rate rate(40);
        ros::Time start_time = ros::Time::now();
        ros::Time last_time = ros::Time::now();

        double last_error = initial_error;
        int stable_count = 0;

        while (ros::ok())
        {
            ros::spinOnce();

            double error = normalizeAngle(target_yaw - current_yaw_);
            ros::Time now = ros::Time::now();

            double dt = (now - last_time).toSec();

            if (dt <= 0.0001)
            {
                dt = 0.025;
            }

            double derivative = (error - last_error) / dt;
            double w = kp * error + kd * derivative;

            w = clamp(w, -max_w, max_w);

            if (std::fabs(error) > tolerance_rad && std::fabs(w) < min_w)
            {
                w = error > 0.0 ? min_w : -min_w;
            }

            geometry_msgs::Twist twist;

            if (std::fabs(error) <= tolerance_rad)
            {
                stable_count++;
                publishDirectCmdVel(twist);

                if (stable_count >= 2)
                {
                    ROS_INFO("[YAW_OK] target=%.3f current=%.3f error=%.3f", target_yaw, current_yaw_, error);
                    return true;
                }
            }
            else
            {
                stable_count = 0;
                twist.angular.z = w;
                publishDirectCmdVel(twist);
            }

            if ((ros::Time::now() - start_time).toSec() > timeout)
            {
                stopRobot();
                ros::spinOnce();

                double final_error = normalizeAngle(target_yaw - current_yaw_);

                ROS_WARN("[YAW_TIMEOUT] target=%.3f current=%.3f error=%.3f tolerance=%.3f",
                         target_yaw, current_yaw_, final_error, tolerance_rad);

                return std::fabs(final_error) <= tolerance_rad * 1.8;
            }

            last_error = error;
            last_time = now;

            rate.sleep();
        }

        stopRobot();
        return false;
    }

    bool alignToTargetYawLoose(double target_yaw, double tolerance_deg = 15.0)
    {
        ros::spinOnce();

        double error = normalizeAngle(target_yaw - current_yaw_);
        double tolerance_rad = tolerance_deg * M_PI / 180.0;

        if (std::fabs(error) <= tolerance_rad)
        {
            ROS_INFO("[YAW_LOOSE_SKIP] target=%.3f current=%.3f error=%.3f tolerance=%.3f",
                     target_yaw, current_yaw_, error, tolerance_rad);
            return true;
        }

        bool ok = alignToTargetYaw(target_yaw, tolerance_deg);

        ros::spinOnce();

        error = normalizeAngle(target_yaw - current_yaw_);

        if (ok || std::fabs(error) <= tolerance_rad * 1.5)
        {
            ROS_WARN("[YAW_LOOSE_OK] target=%.3f current=%.3f error=%.3f tolerance=%.3f",
                     target_yaw, current_yaw_, error, tolerance_rad);
            return true;
        }

        ROS_WARN("[YAW_LOOSE_CONTINUE] target=%.3f current=%.3f error=%.3f tolerance=%.3f",
                 target_yaw, current_yaw_, error, tolerance_rad);

        return true;
    }

    void clearCostmaps()
    {
        std_srvs::Empty srv;

        if (!clear_costmap_client_.call(srv))
        {
            ROS_WARN("[COSTMAP] Clear costmaps failed");
        }

        ros::Duration(0.1).sleep();
    }

    void rotateRecovery()
    {
        rotateByTime(NAV_ROTATE_RECOVERY_W, NAV_ROTATE_RECOVERY_T1);
        rotateByTime(-NAV_ROTATE_RECOVERY_W, NAV_ROTATE_RECOVERY_T2);

        ros::Duration(0.1).sleep();
    }

    void rotateByTime(double angular_speed, double duration)
    {
        geometry_msgs::Twist twist;
        twist.angular.z = angular_speed;

        ros::Time t0 = ros::Time::now();
        ros::Rate rate(30);

        while (ros::ok() && (ros::Time::now() - t0).toSec() < duration)
        {
            publishDirectCmdVel(twist);
            ros::spinOnce();
            rate.sleep();
        }

        stopRobot();
    }

    bool navigateToPointSimple(const Waypoint &wp, const std::string &context)
    {
        ROS_INFO("[%s] -> %s (%.3f, %.3f, yaw=%.3f)",
                 context.c_str(), wp.name.c_str(), wp.x, wp.y, wp.yaw);

        sendMoveBaseGoalNoWait(wp);

        ros::Time start_time = ros::Time::now();
        ros::Rate rate(15);

        while (ros::ok())
        {
            ros::spinOnce();

            double dist = calculateDistance(current_x_, current_y_, wp.x, wp.y);
            double elapsed = (ros::Time::now() - start_time).toSec();

            if (elapsed > goal_timeout_)
            {
                ROS_WARN("[NAV_TIMEOUT] %s -> %s timeout %.2fs dist=%.3f",
                         context.c_str(), wp.name.c_str(), elapsed, dist);

                move_base_.cancelGoal();
                stopRobot();

                return false;
            }

            if (dist <= xy_tolerance_)
            {
                ROS_INFO("[NAV_OK_XY] %s reached %s dist=%.3f",
                         context.c_str(), wp.name.c_str(), dist);

                move_base_.cancelGoal();
                stopRobot();

                return true;
            }

            actionlib::SimpleClientGoalState state = move_base_.getState();

            if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("[NAV_OK_MB] %s succeeded %s dist=%.3f",
                         context.c_str(), wp.name.c_str(), dist);

                stopRobot();
                return true;
            }

            if (state == actionlib::SimpleClientGoalState::ABORTED ||
                state == actionlib::SimpleClientGoalState::REJECTED ||
                state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[NAV_STATE_FAIL] %s -> %s state=%s dist=%.3f",
                         context.c_str(), wp.name.c_str(), state.toString().c_str(), dist);

                move_base_.cancelGoal();
                stopRobot();

                return false;
            }

            rate.sleep();
        }

        stopRobot();
        return false;
    }

    bool navigateThroughPointSimple(const Waypoint &wp, const std::string &context)
    {
        ROS_INFO("[%s] -> %s PASS (%.3f, %.3f)",
                 context.c_str(), wp.name.c_str(), wp.x, wp.y);

        sendMoveBaseGoalNoWait(wp);

        ros::Time start_time = ros::Time::now();
        ros::Rate rate(20);

        while (ros::ok())
        {
            ros::spinOnce();

            double dist = calculateDistance(current_x_, current_y_, wp.x, wp.y);
            double elapsed = (ros::Time::now() - start_time).toSec();

            if (elapsed > goal_timeout_)
            {
                ROS_WARN("[PASS_TIMEOUT] %s -> %s timeout %.2fs dist=%.3f",
                         context.c_str(), wp.name.c_str(), elapsed, dist);

                move_base_.cancelGoal();

                return false;
            }

            if (dist <= pass_tolerance_)
            {
                ROS_INFO("[PASS_OK_NO_STOP] %s passed %s dist=%.3f",
                         context.c_str(), wp.name.c_str(), dist);

                return true;
            }

            actionlib::SimpleClientGoalState state = move_base_.getState();

            if (state == actionlib::SimpleClientGoalState::ABORTED ||
                state == actionlib::SimpleClientGoalState::REJECTED ||
                state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[PASS_STATE_FAIL] %s -> %s state=%s dist=%.3f",
                         context.c_str(), wp.name.c_str(), state.toString().c_str(), dist);

                return false;
            }

            rate.sleep();
        }

        return false;
    }

    bool navigateToPoint(const Waypoint &wp, int index, int total)
    {
        ROS_INFO("Navigating to %s (%d/%d)", wp.name.c_str(), index + 1, total);

        for (int retry = 0; retry <= max_retries_; ++retry)
        {
            if (retry == 1)
            {
                clearCostmaps();
            }

            if (retry == 2)
            {
                rotateRecovery();
                clearCostmaps();
            }

            if (navigateToPointSimple(wp, "RetryNav"))
            {
                return true;
            }

            if (isWithinTolerance(wp))
            {
                return true;
            }
        }

        ROS_WARN("[NAV_CONTINUE_FAIL] %s failed after retries", wp.name.c_str());
        return false;
    }

    bool navigateThroughPoint(const Waypoint &wp, int index, int total)
    {
        ROS_INFO("Passing through %s (%d/%d)", wp.name.c_str(), index + 1, total);

        for (int retry = 0; retry <= max_retries_; ++retry)
        {
            if (retry == 1)
            {
                clearCostmaps();
            }

            if (retry == 2)
            {
                clearCostmaps();
            }

            if (navigateThroughPointSimple(wp, "PassNav"))
            {
                return true;
            }

            if (isWithinPassTolerance(wp))
            {
                return true;
            }
        }

        ROS_WARN("[PASS_CONTINUE_FAIL] %s failed after retries", wp.name.c_str());
        return false;
    }

    bool runContinuousPassPathNoStop(const std::vector<Waypoint> &path,
                                     const std::string &tag,
                                     bool reverse_mode,
                                     double timeout_per_point = 1.0,
                                     int tight_first_points = 0,
                                     double tight_tolerance = 0.18)
    {
        if (path.empty())
        {
            return true;
        }

        if (reverse_mode)
        {
            enableReverseForLocalPlanner();
        }

        ROS_INFO("[%s] Continuous path start, points=%lu", tag.c_str(), path.size());

        size_t idx = 0;
        sendMoveBaseGoalNoWait(path[idx]);

        ros::Time point_start = ros::Time::now();
        ros::Rate rate(30);

        while (ros::ok() && idx < path.size())
        {
            ros::spinOnce();

            const Waypoint &wp = path[idx];
            bool last = idx + 1 >= path.size();

            double dist = calculateDistance(current_x_, current_y_, wp.x, wp.y);
            double tolerance = last ? xy_tolerance_ : pass_tolerance_;

            if (wp.name == "Region 3")
            {
                tolerance = 0.15;
            }

            if (static_cast<int>(idx) < tight_first_points)
            {
                tolerance = tight_tolerance;
            }

            if (dist <= tolerance)
            {
                ROS_INFO("[%s] pass %s %lu/%lu dist=%.3f tolerance=%.3f",
                         tag.c_str(), wp.name.c_str(), idx + 1, path.size(), dist, tolerance);

                idx++;

                if (idx >= path.size())
                {
                    move_base_.cancelGoal();
                    stopRobot();

                    if (reverse_mode)
                    {
                        restoreLocalPlannerParams();
                    }

                    return true;
                }

                sendMoveBaseGoalNoWait(path[idx]);
                point_start = ros::Time::now();
            }

            if ((ros::Time::now() - point_start).toSec() > timeout_per_point)
            {
                ROS_WARN("[%s] timeout at %s %lu/%lu dist=%.3f tolerance=%.3f, switch next",
                         tag.c_str(), wp.name.c_str(), idx + 1, path.size(), dist, tolerance);

                idx++;

                if (idx >= path.size())
                {
                    move_base_.cancelGoal();
                    stopRobot();

                    if (reverse_mode)
                    {
                        restoreLocalPlannerParams();
                    }

                    return true;
                }

                sendMoveBaseGoalNoWait(path[idx]);
                point_start = ros::Time::now();
            }

            actionlib::SimpleClientGoalState state = move_base_.getState();

            if (state == actionlib::SimpleClientGoalState::ABORTED ||
                state == actionlib::SimpleClientGoalState::REJECTED ||
                state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[%s] state fail at %s state=%s, switch next",
                         tag.c_str(), wp.name.c_str(), state.toString().c_str());

                idx++;

                if (idx >= path.size())
                {
                    move_base_.cancelGoal();
                    stopRobot();

                    if (reverse_mode)
                    {
                        restoreLocalPlannerParams();
                    }

                    return true;
                }

                sendMoveBaseGoalNoWait(path[idx]);
                point_start = ros::Time::now();
            }

            rate.sleep();
        }

        move_base_.cancelGoal();
        stopRobot();

        if (reverse_mode)
        {
            restoreLocalPlannerParams();
        }

        return true;
    }

    void enableReverseForLocalPlanner()
    {
        if (reverse_param_modified_)
        {
            return;
        }

        nh_.param("/move_base/DWAPlannerROS/min_vel_x", backup_min_vel_x_, 0.0);
        nh_.param("/move_base/DWAPlannerROS/escape_vel", backup_escape_vel_, -0.1);
        nh_.param("/move_base/TrajectoryPlannerROS/min_vel_x", backup_traj_min_vel_x_, 0.0);

        nh_.param("/move_base/DWAPlannerROS/max_vel_x", backup_dwa_max_vel_x_, 0.35);
        nh_.param("/move_base/DWAPlannerROS/max_trans_vel", backup_dwa_max_trans_vel_, 0.35);
        nh_.param("/move_base/DWAPlannerROS/acc_lim_x", backup_dwa_acc_lim_x_, 0.8);

        nh_.param("/move_base/TrajectoryPlannerROS/max_vel_x", backup_traj_max_vel_x_, 0.35);
        nh_.param("/move_base/TrajectoryPlannerROS/acc_lim_x", backup_traj_acc_lim_x_, 0.8);

        nh_.param("/move_base/TebLocalPlannerROS/max_vel_x", backup_teb_max_vel_x_, 0.4);
        nh_.param("/move_base/TebLocalPlannerROS/acc_lim_x", backup_teb_acc_lim_x_, 0.8);
        nh_.param("/move_base/TebLocalPlannerROS/max_vel_x_backwards", backup_teb_max_vel_x_backwards_, 0.2);
        nh_.param("/move_base/TebLocalPlannerROS/allow_backward_motion", backup_teb_allow_backward_motion_, false);

        const double v = NAV_REVERSE_SPEED;
        const double acc = NAV_REVERSE_ACC;

        ros::param::set("/move_base/DWAPlannerROS/min_vel_x", -v);
        ros::param::set("/move_base/DWAPlannerROS/max_vel_x", v);
        ros::param::set("/move_base/DWAPlannerROS/max_trans_vel", v);
        ros::param::set("/move_base/DWAPlannerROS/escape_vel", -v);
        ros::param::set("/move_base/DWAPlannerROS/acc_lim_x", acc);

        ros::param::set("/move_base/TrajectoryPlannerROS/min_vel_x", -v);
        ros::param::set("/move_base/TrajectoryPlannerROS/max_vel_x", v);
        ros::param::set("/move_base/TrajectoryPlannerROS/acc_lim_x", acc);

        ros::param::set("/move_base/TebLocalPlannerROS/allow_backward_motion", true);
        ros::param::set("/move_base/TebLocalPlannerROS/max_vel_x", v);
        ros::param::set("/move_base/TebLocalPlannerROS/max_vel_x_backwards", v);
        ros::param::set("/move_base/TebLocalPlannerROS/acc_lim_x", acc);

        reverse_param_modified_ = true;

        ROS_WARN("[REVERSE] Local planner reverse mode enabled");
    }

    void restoreLocalPlannerParams()
    {
        if (!reverse_param_modified_)
        {
            return;
        }

        ros::param::set("/move_base/DWAPlannerROS/min_vel_x", backup_min_vel_x_);
        ros::param::set("/move_base/DWAPlannerROS/escape_vel", backup_escape_vel_);
        ros::param::set("/move_base/TrajectoryPlannerROS/min_vel_x", backup_traj_min_vel_x_);

        ros::param::set("/move_base/DWAPlannerROS/max_vel_x", backup_dwa_max_vel_x_);
        ros::param::set("/move_base/DWAPlannerROS/max_trans_vel", backup_dwa_max_trans_vel_);
        ros::param::set("/move_base/DWAPlannerROS/acc_lim_x", backup_dwa_acc_lim_x_);

        ros::param::set("/move_base/TrajectoryPlannerROS/max_vel_x", backup_traj_max_vel_x_);
        ros::param::set("/move_base/TrajectoryPlannerROS/acc_lim_x", backup_traj_acc_lim_x_);

        ros::param::set("/move_base/TebLocalPlannerROS/max_vel_x", backup_teb_max_vel_x_);
        ros::param::set("/move_base/TebLocalPlannerROS/acc_lim_x", backup_teb_acc_lim_x_);
        ros::param::set("/move_base/TebLocalPlannerROS/max_vel_x_backwards", backup_teb_max_vel_x_backwards_);
        ros::param::set("/move_base/TebLocalPlannerROS/allow_backward_motion", backup_teb_allow_backward_motion_);

        reverse_param_modified_ = false;

        ROS_WARN("[REVERSE] Local planner params restored");
    }

    bool runPathPoints(const std::vector<Waypoint> &path, const std::string &tag)
    {
        if (path.empty())
        {
            return true;
        }

        enableReverseForLocalPlanner();

        for (size_t i = 0; i < path.size(); ++i)
        {
            ros::spinOnce();

            const Waypoint &wp = path[i];

            ROS_INFO("[%s] Point %zu/%zu -> %.3f %.3f yaw=%.3f",
                     tag.c_str(), i + 1, path.size(), wp.x, wp.y, wp.yaw);

            bool ok = navigateToPoint(wp, static_cast<int>(i), static_cast<int>(path.size()));

            if (!ok)
            {
                ROS_WARN("[RUN_PATH_CONTINUE] %s failed at %s index=%lu/%lu",
                         tag.c_str(), wp.name.c_str(), i + 1, path.size());
            }

            ros::Duration(wait_between_).sleep();
        }

        restoreLocalPlannerParams();

        return true;
    }

    bool bowPathForRegion1()
    {
        ROS_INFO("[BOWPATH_REGION1] Start");

        bool ok = runPathPoints(region1_path_points_, "Region1Path");

        if (!ok)
        {
            ROS_WARN("[BOWPATH_REGION1] failed");
        }

        return true;
    }

    bool bowPathForRegion2()
    {
        ROS_INFO("[BOWPATH_REGION2] Start");

        bool ok = runPathPoints(region2_path_points_, "Region2Path");

        if (!ok)
        {
            ROS_WARN("[BOWPATH_REGION2] failed");
        }

        return true;
    }

    bool bowPathForRegion3New()
    {
        ROS_INFO("[BOWPATH_REGION3_NEW] Start");

        bool ok = runPathPoints(new_region3_clean_points_, "Region3NewPath");

        if (!ok)
        {
            ROS_WARN("[BOWPATH_REGION3_NEW] failed");
        }

        return true;
    }

    bool continuousRegion2ToRegion3()
    {
        std::vector<Waypoint> path;
        path.push_back(center_point_);
        path.push_back(mid_center_to_r3_);
        path.push_back(r3_clean5_point_);
        path.push_back(waypoints_[2]);

        bool ok = runContinuousPassPathNoStop(path, "Continuous_R2_To_R3", true, 8.0);

        return ok;
    }

    bool continuousRegion1ToRegion3()
    {
        std::vector<Waypoint> path;
        path.push_back(r1_middle);
        path.push_back(r1_return_point_);
        path.push_back(mid_center_to_r1_);
        path.push_back(center_point_);
        path.push_back(mid_center_to_r3_);
        path.push_back(r3_clean5_point_);
        path.push_back(waypoints_[2]);

        bool ok = runContinuousPassPathNoStop(path, "Continuous_R1_To_R3", true, 8.0, 2, 0.16);

        return ok;
    }

    bool continuousRegion3ToRegion1()
    {
        std::vector<Waypoint> path;
        path.push_back(r3_clean5_point_);
        path.push_back(mid_center_to_r3_);
        path.push_back(center_point_);
        path.push_back(mid_center_to_r1_);
        path.push_back(waypoints_[0]);

        bool ok = runContinuousPassPathNoStop(path, "Continuous_R3_To_R1", false, 8.0);

        alignToTargetYawLoose(waypoints_[0].yaw, 15.0);

        return ok;
    }

    bool continuousRegion3ToFinal()
    {
        std::vector<Waypoint> path;
        path.push_back(waypoints_[2]);
        path.push_back(back);
        path.push_back(waypoints_[4]);

        bool ok = runContinuousPassPathNoStop(path, "Continuous_R3_To_Final", false, 10.0);

        alignToTargetYawLoose(waypoints_[4].yaw, 15.0);

        return ok;
    }

    void finishNavigation()
    {
        ROS_INFO("[NAV_FINISH] Navigation finished");

        move_base_.cancelGoal();

        stopRobot();
        restoreLocalPlannerParams();

        is_navigating_ = false;
    }

    void abortNavigation()
    {
        ROS_ERROR("[NAV_ABORT] current=(%.3f, %.3f), yaw=%.3f, tag=%d",
                  current_x_, current_y_, current_yaw_, detected_tag_id_.load());

        move_base_.cancelGoal();

        stopRobot();
        restoreLocalPlannerParams();

        is_navigating_ = false;
    }

    // ===================== 核心导航逻辑 =====================
    void startNavigation()
    {
        ROS_ERROR("[TRACE] startNavigation ENTER");

        // ===================== 公共三个点（所有分支共享） =====================
        if (!navigateThroughPoint(start_to_r2_extra_point_, 0, 3))
            ROS_WARN("[CONTINUE] start_to_r2_extra_point_ failed");
        if (!navigateThroughPoint(mid_center_to_r3_, 1, 3))
            ROS_WARN("[CONTINUE] mid_center_to_r3_ failed");
        if (!navigateToPoint(region2_entry_point_, 2, 3))
            ROS_WARN("[CONTINUE] region2_entry_point_ failed");

        int final_tag_id = detected_tag_id_.load();
        ROS_ERROR("[TRACE] final_tag_id=%d", final_tag_id);

        // ===================== 分支 1：ID == 1（已修改） =====================
        if (final_tag_id == 1)
        {
            ROS_ERROR("[TRACE] HIT ID==1 FLOW");
            std::vector<Waypoint> points;
            // MODIFIED: R2_P2 改为 (1.9, 2.055, -0.75)
            points.push_back(Waypoint{"R2_P2", 1.9, 2.055, -0.75});
            points.push_back(Waypoint{"R2_P3", 2.457, 1.832, -0.75});
            points.push_back(Waypoint{"mid_center_to_r1_", 2.650, 1.120, -1.570});
            points.push_back(Waypoint{"Region1", 2.510, 0.718, -2.350});
            // MODIFIED: R1_P2 改为 (2.465, 0.34, -2.35)
            points.push_back(Waypoint{"R1_P2", 2.465, 0.34, -2.350});
            points.push_back(Waypoint{"R1_P3", 2.021, 0.029, -2.350});
            points.push_back(Waypoint{"R1_P4", 2.021, 0.340, -2.350});
            points.push_back(Waypoint{"R1_P5", 2.500, 0.718, -2.350});
            points.push_back(Waypoint{"mid_center_to_r1_", 2.650, 1.120, -1.570});
            points.push_back(Waypoint{"center_point_yaw_minus_pi_", 2.330, 2.210, -0.753});
            points.push_back(Waypoint{"mid_center_to_r3_back_", 1.350, 2.450, 0.000});
            points.push_back(Waypoint{"Region3", 0.870, 2.255, 0.753});
            points.push_back(Waypoint{"R3_P2", 0.720, 1.935, 0.750});
            points.push_back(Waypoint{"R3_P3", 0.191, 1.580, 0.750});
            points.push_back(Waypoint{"R3_P4", 0.3, 2.035, 0.750});          // 已改
            points.push_back(Waypoint{"R3_P5", 0.882, 2.300, 0.750});
            points.push_back(Waypoint{"R3_extra", 0.1, 2.0, 1.582});        // 已改
            points.push_back(Waypoint{"Region4", 0.043, -0.160, 1.582});

            std::vector<bool> ignore_flags = {
                true,  // R2_P2
                false, // R2_P3
                false, // mid_center_to_r1_
                false, // Region1
                true,  // R1_P2
                false, // R1_P3
                true,  // R1_P4
                true,  // R1_P5
                false, // mid_center_to_r1_
                false, // center_point_yaw_minus_pi_
                false, // mid_center_to_r3_back_
                false, // Region3
                true,  // R3_P2
                false, // R3_P3
                true,  // R3_P4
                true,  // R3_P5
                false, // R3_extra
                false  // Region4
            };

            for (size_t i = 0; i < points.size(); ++i) {
                if (ignore_flags[i]) {
                    if (!navigateThroughPoint(points[i], i, points.size()))
                        ROS_WARN("[CONTINUE] %s through failed", points[i].name.c_str());
                } else {
                    if (!navigateToPoint(points[i], i, points.size()))
                        ROS_WARN("[CONTINUE] %s to failed", points[i].name.c_str());
                }
                ros::Duration(wait_between_).sleep();
            }
            finishNavigation();
            return;
        }

        // ===================== 分支 3：ID == 3 =====================
        if (final_tag_id == 3)
        {
            ROS_ERROR("[TRACE] HIT ID==3 FLOW");
            std::vector<Waypoint> points;
            points.push_back(Waypoint{"R2_P2", 2.272, 2.055, -0.75});
            points.push_back(Waypoint{"R2_P3", 2.457, 1.832, -0.75});
            points.push_back(Waypoint{"R2_P4", 2.472, 2.051, -0.75});
            points.push_back(Waypoint{"R2_P5", 1.850, 2.250, -0.75});
            points.push_back(Waypoint{"mid_center_to_r3_back_", 1.350, 2.450, 0.000});
            points.push_back(Waypoint{"Region3", 0.870, 2.3, 0.753});
            points.push_back(Waypoint{"R3_P2", 0.820, 2.035, 0.750});
            points.push_back(Waypoint{"R3_P3", 0.180, 1.580, 0.750});
            points.push_back(Waypoint{"R3_P4", 0.2, 2.041, 0.750});
            points.push_back(Waypoint{"R3_P5", 0.882, 2.300, 0.750});
            points.push_back(Waypoint{"mid_center_to_r3_back_", 1.350, 2.450, 0.000});
            points.push_back(Waypoint{"mid_center_to_r1_", 2.650, 1.120, -1.570});
            points.push_back(Waypoint{"Region1", 2.510, 0.718, -2.350});
            points.push_back(Waypoint{"R1_P2", 2.4, 0.34, -2.350});
            points.push_back(Waypoint{"R1_P3", 2.021, 0.029, -2.350});
            points.push_back(Waypoint{"R1_P4", 2.021, 0.34, -2.350});
            points.push_back(Waypoint{"R1_P5", 2.465, 0.34, -2.400});
            points.push_back(Waypoint{"R1_P5_extra", 2.465, 0.34, -2.400});
            points.push_back(Waypoint{"Region4", 0.043, -0.160, -3.14});

            std::vector<bool> ignore_flags = {
                true,  // R2_P2
                false, // R2_P3
                true,  // R2_P4
                true,  // R2_P5
                false, // mid_center_to_r3_back_
                false, // Region3
                true,  // R3_P2
                false, // R3_P3
                true,  // R3_P4
                true,  // R3_P5
                false, // mid_center_to_r3_back_
                false, // mid_center_to_r1_
                false, // Region1
                true,  // R1_P2
                false, // R1_P3
                true,  // R1_P4
                true,  // R1_P5
                true,  // R1_P5_extra
                false  // Region4
            };

            for (size_t i = 0; i < points.size(); ++i) {
                if (ignore_flags[i]) {
                    if (!navigateThroughPoint(points[i], i, points.size()))
                        ROS_WARN("[CONTINUE] %s through failed", points[i].name.c_str());
                } else {
                    if (!navigateToPoint(points[i], i, points.size()))
                        ROS_WARN("[CONTINUE] %s to failed", points[i].name.c_str());
                }
                ros::Duration(wait_between_).sleep();
            }
            finishNavigation();
            return;
        }

        // ===================== 默认分支（未知 tag） =====================
        ROS_WARN("[TRACE] Unknown tag, run default flow");
        if (!bowPathForRegion2())
            ROS_WARN("[CONTINUE] bowPathForRegion2 failed");

        continuousRegion2ToRegion3();

        if (!bowPathForRegion3New())
            ROS_WARN("[CONTINUE] bowPathForRegion3New failed");

        continuousRegion3ToRegion1();

        if (!bowPathForRegion1())
            ROS_WARN("[CONTINUE] bowPathForRegion1 failed");

        if (!navigateToPoint(waypoints_[3], 10, 14))
            ROS_WARN("[CONTINUE] waypoints_[3] failed");

        finishNavigation();
    }

private:
    ros::NodeHandle nh_;
    MoveBaseClient move_base_;

    ros::Publisher cmd_vel_pub_;

    ros::Subscriber odom_sub_;
    ros::Subscriber key_sub_;
    ros::Subscriber trigger_sub_;
    ros::Subscriber apriltag_sub_;

    ros::ServiceClient clear_costmap_client_;

    std::vector<Waypoint> waypoints_;

    Waypoint r1_middle;
    Waypoint center_point_;
    Waypoint center_point_yaw_minus_pi_;
    Waypoint start_to_r2_extra_point_;
    Waypoint mid_center_to_r1_;
    Waypoint mid_center_to_r3_;
    Waypoint r3_clean5_point_;
    Waypoint region3_entry_;
    Waypoint r1_return_point_;
    Waypoint region2_entry_point_;
    Waypoint back;

    std::vector<Waypoint> region1_path_points_;
    std::vector<Waypoint> region2_path_points_;
    std::vector<Waypoint> new_region3_clean_points_;

    std::atomic<bool> is_navigating_;

    std::string key_;

    double current_x_;
    double current_y_;
    double current_yaw_;

    double wait_between_;
    double goal_timeout_;

    double xy_tolerance_;
    double pass_tolerance_;

    int max_retries_;
    int recovery_attempts_;

    std::atomic<int> detected_tag_id_;

    double start_x_;
    double start_y_;
    double start_yaw_;

    bool reverse_param_modified_;

    double backup_min_vel_x_;
    double backup_escape_vel_;
    double backup_traj_min_vel_x_;
    double backup_dwa_max_vel_x_;
    double backup_dwa_max_trans_vel_;
    double backup_dwa_acc_lim_x_;
    double backup_traj_max_vel_x_;
    double backup_traj_acc_lim_x_;
    double backup_teb_max_vel_x_;
    double backup_teb_acc_lim_x_;
    double backup_teb_max_vel_x_backwards_;

    bool backup_teb_allow_backward_motion_;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "navigation_demo");

    ros::NodeHandle nh;

    double wait_between = nh.param("wait_between_seconds", 0.01);
    double goal_timeout = nh.param("goal_timeout", 15.0);

    NavigationController controller(wait_between, goal_timeout);

    ROS_INFO("Navigation node started, waiting for trigger signal...");

    ros::spin();

    return 0;
}