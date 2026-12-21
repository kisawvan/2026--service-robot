// ============================================================
// 多区域清扫导航控制器 —— v9 (2026-08-16)
// ------------------------------------------------------------
// v9 相对 v8 的调整:
//   ① ID=1 区域1→区域3 入口 x 由 0.68 改为 0.75 → (0.75, 1.572, 0)
// 保留(v8):已清理 region3_entry_/bowPathWithEntry 死代码、
// 全程一套速度(前进4/倒车4/线加2/角速1/角加0.5)、
// 前往区域4 速度 6.0、清扫逐点精确、区域间"中心点+入口"两点过渡
// 依赖零新增,CMakeLists / launch 无需改动
// ============================================================

// ==================== 宏清理(放置在所有 include 之前) ====================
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
#include <cstdlib>
#include <algorithm>

// ==================== ROS 头文件 ====================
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

// ==================== [TUNE] 运行参数集中配置 ====================
// [v6] 全程一套速度(清扫与转移统一):
//      前进 4.0 / 倒车 4.0 / 线加 2.0 / 角速 1.0 / 角加 0.5
// ---- 速度/加速度(经 move_base 局部规划器生效) ----
#define NAV_CLEAN_LINEAR_MAX 4.0  // 最大前进线速度 (m/s)[v6 由3.0改为4.0]
#define NAV_CLEAN_LINEAR_MIN -4.0 // 倒车速度 (m/s),负值 [v6 由-1.5改为-4.0]
#define NAV_CLEAN_ACC 2.0         // 线加速度 (m/s^2)

// ---- [MOD] 转移段速度(与清扫统一为同一套,保留宏以兼容;如需分开调改这里) ----
#define NAV_TRANSIT_LINEAR_MAX 4.0  // 转移段最大前进线速度 (m/s)[v6 统一]
#define NAV_TRANSIT_LINEAR_MIN -4.0 // 转移段倒车速度 (m/s)[v6 统一]
#define NAV_TRANSIT_ACC 2.0         // 转移段线加速度 (m/s^2)
#define NAV_TRANSIT_THETA_MAX 1.0   // 转移段最大角速度 (rad/s)
#define NAV_TRANSIT_THETA_ACC 0.5   // 转移段角加速度 (rad/s^2)[v6 由1.2改为0.5]

// ---- 旋转对齐(PD 闭环,直接发 /cmd_vel) ----
#define NAV_ALIGN_KP 4.5         // 比例增益
#define NAV_ALIGN_KD 0.20        // [v3] 微分增益(参考版手感,转向更果断)
#define NAV_ALIGN_MAX_W 1.6      // [v3] 最大旋转角速度 (rad/s)(参考版手感)
#define NAV_ALIGN_MIN_W 0.35     // 最小旋转角速度 (rad/s),克服静摩擦
#define NAV_ALIGN_TIGHT_DEG 3.0  // 严格对齐容差(度)
#define NAV_ALIGN_LOOSE_DEG 20.0 // 宽松对齐容差(度),更大=更快,减少入口/转移等待

// ---- planner 角速度/角加速度(倒车转向、弓字形转弯用) ----
#define NAV_THETA_MAX 1.0 // 清扫段最大角速度 (rad/s)
#define NAV_THETA_ACC 0.5 // 清扫段角加速度 (rad/s^2)[v6 由1.2改为0.5]

// ---- 旋转恢复 ----
#define NAV_ROTATE_RECOVERY_W 1.0  // 恢复旋转角速度 (rad/s)
#define NAV_ROTATE_RECOVERY_T1 1.0 // 正转时长 (s)
#define NAV_ROTATE_RECOVERY_T2 0.5 // 反转时长 (s)

// ---- 导航容差/超时 ----
#define NAV_XY_TOLERANCE 0.12          // 单点到位容差 (m) —— 同第二份 xy_tolerance_
#define NAV_PASS_TOLERANCE 0.45        // 途径点通过容差 (m),达到即发下一个点 —— 同第二份 pass_tolerance_
#define NAV_ENTRY_TOLERANCE 0.18       // [MOD] 区域入口点到位容差 (m)
                                       // 入口点本身就是清扫覆盖点,不能忽略:仍精确到位,仅比清扫点略宽松
#define NAV_CLEAN_PASS_TOLERANCE 0.20  // [MOD] 清扫路径点间通过容差 (m),弓字形连发衔接不减速
#define NAV_CENTER_TOLERANCE 0.60      // [MOD] 指定朝向的中心点通过容差 (m)
                                       // 中心点只是"经过",放大容差让其更快滑过不停顿
#define NAV_CENTER_TOLERANCE_WIDE 0.70 // [v7] ID=1 区域1→区域3 中心点通过容差 (m),更大更顺滑
#define NAV_FINAL_LINEAR_MAX 6.0       // [v7] 前往区域4 的转移线速度 (m/s),单独提速
#define NAV_PASS_TIMEOUT 8.0           // 途径点单点超时 (s),超时自动跳到下一点
#define NAV_WAIT_BETWEEN 0.01          // 路径点间等待 (s),默认几乎不等待 —— 同第二份

// 航点结构体
struct Waypoint
{
    std::string name;
    double x;
    double y;
    double yaw; // 目标朝向(弧度)
};

class NavigationController
{
public:
    NavigationController(double wait_between = NAV_WAIT_BETWEEN, double goal_timeout = 15.0)
        : move_base_("move_base", true),
          is_navigating_(false),
          current_x_(0.0),
          current_y_(0.0),
          current_yaw_(0.0),
          wait_between_(wait_between),
          goal_timeout_(goal_timeout),
          key_(""),
          xy_tolerance_(NAV_XY_TOLERANCE),
          pass_tolerance_(NAV_PASS_TOLERANCE),
          max_retries_(2),
          detected_tag_id_(-1),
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

        ROS_INFO("NavigationController initialized");
    }

    // ==================== 航点初始化(坐标与第一份代码完全一致) ====================
    void initWaypoints()
    {
        waypoints_.clear();

        Waypoint wp1;
        wp1.name = "Region 1 Entry (New)";
        wp1.x = 1.85;
        wp1.y = 0.485;
        wp1.yaw = 0;
        waypoints_.push_back(wp1);

        Waypoint wp2;
        wp2.name = "Region 2";
        wp2.x = 2.1;
        wp2.y = 1.88;
        wp2.yaw = 0.0;
        waypoints_.push_back(wp2);

        Waypoint wp3;
        wp3.name = "Region 3 Entry (New)";
        wp3.x = 0.70;
        wp3.y = 1.572;
        wp3.yaw = 1.516;
        waypoints_.push_back(wp3);

        Waypoint wp4;
        wp4.name = "Region 4";
        wp4.x = 0.04;
        wp4.y = -0.15;
        wp4.yaw = 0.0;
        waypoints_.push_back(wp4);

        // 区域1的入口点(用于ID=3时,从区域3到区域1)
        region1_entry_.name = "Region1 Entry";
        region1_entry_.x = 2.008;
        region1_entry_.y = 0.772;
        region1_entry_.yaw = -1.5708;

        center_point_.name = "Center Point";
        center_point_.x = 1.366;
        center_point_.y = 1.087;
        center_point_.yaw = 0.0;

        // 中间点
        mid_center_to_r1_.name = "Mid Center to R1";
        mid_center_to_r1_.x = 2.586;
        mid_center_to_r1_.y = 1.148;
        mid_center_to_r1_.yaw = -1.614;

        mid_center_to_r3_.name = "Mid Center to R3";
        mid_center_to_r3_.x = 1.30;
        mid_center_to_r3_.y = 2.42;
        mid_center_to_r3_.yaw = 0;
    }

    // 三区域弓字形路径点(坐标与第一份代码完全一致)
    void initRegionPathPoints()
    {
        region1_path_points_.clear();
        region2_path_points_.clear();
        region3_path_points_.clear();

        auto mk = [](const std::string &name, double x, double y, double yaw)
        {
            Waypoint p;
            p.name = name;
            p.x = x;
            p.y = y;
            p.yaw = yaw;
            return p;
        };

        // Region1 (原有5点路径,yaw=0)
        double y1 = 0;
        region1_path_points_.push_back(mk("R1_P1", 2.15, 0.50, y1));
        region1_path_points_.push_back(mk("R1_P2", 2.45, 0.27, y1));
        region1_path_points_.push_back(mk("R1_P3", 2.15, 0.26, y1));
        region1_path_points_.push_back(mk("R1_P4", 1.83, 0.26, y1));
        region1_path_points_.push_back(mk("R1_P5", 2.15, 0.02, y1));

        // Region2
        double y2 = waypoints_[1].yaw;
        region2_path_points_.push_back(mk("R2_P1", 2.42, 2.055, y2));
        region2_path_points_.push_back(mk("R2_P2", 2.1, 2.055, y2));
        region2_path_points_.push_back(mk("R2_P3", 1.87, 2.055, y2));
        region2_path_points_.push_back(mk("R2_P4", 2.1, 2.28, y2));

        // Region3 (原有5点路径,yaw=1.558)
        double y3 = 1.558;
        region3_path_points_.push_back(mk("R3_P1", 0.629, 2.0, y3));
        region3_path_points_.push_back(mk("R3_P2", 0.395, 1.555, y3));
        region3_path_points_.push_back(mk("R3_P3", 0.437, 2.28, y3));
        region3_path_points_.push_back(mk("R3_P3", 0.629, 2.28, y3));
        region3_path_points_.push_back(mk("R3_P4", 0.21, 2.0, y3));

        ROS_INFO("[PATH_INIT] R1:%zu R2:%zu R3:%zu",
                 region1_path_points_.size(), region2_path_points_.size(), region3_path_points_.size());
    }

    // 新增清扫路径(坐标与第一份代码完全一致)
    void initNewRegionPaths()
    {
        new_region1_clean_points_.clear();
        new_region3_clean_points_.clear();

        auto mk = [](const std::string &name, double x, double y, double yaw)
        {
            Waypoint p;
            p.name = name;
            p.x = x;
            p.y = y;
            p.yaw = yaw;
            return p;
        };

        // 区域1的新清扫路径 (yaw=-1.558)
        double y1 = -1.558;
        new_region1_clean_points_.push_back(mk("R1_Clean1", 2.008, 0.3, y1));
        new_region1_clean_points_.push_back(mk("R1_Clean2", 2.22, 0.007, y1));
        new_region1_clean_points_.push_back(mk("R1_Clean3", 2.22, 0.3, y1));
        new_region1_clean_points_.push_back(mk("R1_Clean4", 2.22, 0.772, y1));
        new_region1_clean_points_.push_back(mk("R1_Clean4", 2.465, 0.3, y1));

        // 区域3的新清扫路径 (yaw=1.55)
        double y3 = 1.55;
        new_region3_clean_points_.push_back(mk("R3_Clean1", 0.7, 2.32, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean2", 1.30, 1.0, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean3", 0.437, 2.18, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean4", 0.585, 1.55, y3));
        new_region3_clean_points_.push_back(mk("R3_Clean5", 0.629, 2.18, y3));

        ROS_INFO("[NEW_PATH] R1New:%zu R3New:%zu",
                 new_region1_clean_points_.size(), new_region3_clean_points_.size());
    }

    // ==================== 回调 ====================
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

    // ==================== 工具函数 ====================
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
            angle -= 2.0 * M_PI;
        while (angle < -M_PI)
            angle += 2.0 * M_PI;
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
        sendMoveBaseGoalNoWaitWithYaw(wp, wp.yaw);
    }

    // [MOD] 不锁朝向版:目标 yaw 用当前朝向。
    // 用于连续路径的中间点——move_base 不会为中间点旋转,直接朝位置走,消除左右摆头
    void sendMoveBaseGoalNoWaitNoYaw(const Waypoint &wp)
    {
        sendMoveBaseGoalNoWaitWithYaw(wp, current_yaw_);
    }

    void sendMoveBaseGoalNoWaitWithYaw(const Waypoint &wp, double target_yaw)
    {
        move_base_msgs::MoveBaseGoal goal;
        goal.target_pose.header.frame_id = "map";
        goal.target_pose.header.stamp = ros::Time::now();
        goal.target_pose.pose.position.x = wp.x;
        goal.target_pose.pose.position.y = wp.y;
        goal.target_pose.pose.position.z = 0.0;

        tf::Quaternion q = tf::createQuaternionFromYaw(target_yaw);
        goal.target_pose.pose.orientation.x = q.x();
        goal.target_pose.pose.orientation.y = q.y();
        goal.target_pose.pose.orientation.z = q.z();
        goal.target_pose.pose.orientation.w = q.w();

        move_base_.sendGoal(goal);
    }

    // ==================== [MOD] PD闭环旋转对齐(参考第二份代码) ====================
    bool alignToTargetYaw(double target_yaw, double tolerance_deg = NAV_ALIGN_TIGHT_DEG)
    {
        const double kp = NAV_ALIGN_KP;
        const double kd = NAV_ALIGN_KD;
        const double max_w = NAV_ALIGN_MAX_W;
        const double min_w = NAV_ALIGN_MIN_W;
        const double tolerance_rad = tolerance_deg * M_PI / 180.0;

        ros::spinOnce();
        double initial_error = normalizeAngle(target_yaw - current_yaw_);
        double timeout = std::max(0.5, std::fabs(initial_error) / max_w + 0.3);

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
                dt = 0.025;

            double derivative = (error - last_error) / dt;
            double w = kp * error + kd * derivative;
            w = clamp(w, -max_w, max_w);

            // 误差未达容差时保证最小角速度(克服静摩擦)
            if (std::fabs(error) > tolerance_rad && std::fabs(w) < min_w)
            {
                w = error > 0.0 ? min_w : -min_w;
            }

            geometry_msgs::Twist twist;

            if (std::fabs(error) <= tolerance_rad)
            {
                stable_count++;
                publishDirectCmdVel(twist); // 停转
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
                ROS_WARN("[YAW_TIMEOUT] target=%.3f current=%.3f error=%.3f tol=%.3f",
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

    // 宽松对齐:15°内不转,直接继续;用于转移途中,减少等待
    bool alignToTargetYawLoose(double target_yaw, double tolerance_deg = NAV_ALIGN_LOOSE_DEG)
    {
        ros::spinOnce();
        double error = normalizeAngle(target_yaw - current_yaw_);
        double tolerance_rad = tolerance_deg * M_PI / 180.0;

        if (std::fabs(error) <= tolerance_rad)
        {
            ROS_INFO("[YAW_LOOSE_SKIP] target=%.3f current=%.3f error=%.3f", target_yaw, current_yaw_, error);
            return true;
        }

        bool ok = alignToTargetYaw(target_yaw, tolerance_deg);
        ros::spinOnce();
        error = normalizeAngle(target_yaw - current_yaw_);

        if (ok || std::fabs(error) <= tolerance_rad * 1.5)
        {
            ROS_WARN("[YAW_LOOSE_OK] target=%.3f current=%.3f error=%.3f", target_yaw, current_yaw_, error);
            return true;
        }

        ROS_WARN("[YAW_LOOSE_CONTINUE] target=%.3f current=%.3f error=%.3f", target_yaw, current_yaw_, error);
        return true;
    }

    // ==================== 恢复机制 ====================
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

    // ==================== 单点导航 ====================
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
                ROS_INFO("[NAV_OK_XY] %s reached %s dist=%.3f", context.c_str(), wp.name.c_str(), dist);
                move_base_.cancelGoal();
                stopRobot(); // [v3] 逐点精确:到位停稳,姿态对准再走下一段
                return true;
            }

            actionlib::SimpleClientGoalState state = move_base_.getState();
            if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("[NAV_OK_MB] %s succeeded %s dist=%.3f", context.c_str(), wp.name.c_str(), dist);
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

    // 快速通过点:达到 pass_tolerance_ 即成功(不强制停在点中心),用于连续转移
    bool navigateThroughPointSimple(const Waypoint &wp, const std::string &context)
    {
        ROS_INFO("[%s] -> %s PASS (%.3f, %.3f)", context.c_str(), wp.name.c_str(), wp.x, wp.y);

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
                ROS_INFO("[PASS_OK_NO_STOP] %s passed %s dist=%.3f", context.c_str(), wp.name.c_str(), dist);
                return true;
            }

            actionlib::SimpleClientGoalState state = move_base_.getState();
            if (state == actionlib::SimpleClientGoalState::ABORTED ||
                state == actionlib::SimpleClientGoalState::REJECTED ||
                state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[PASS_STATE_FAIL] %s -> %s state=%s", context.c_str(), wp.name.c_str(), state.toString().c_str());
                return false;
            }

            rate.sleep();
        }

        return false;
    }

    // 单点导航 + 重试(清代价地图 / 旋转恢复)
    // [v3] 转移提速仅在非清扫段启用:清扫路径(runPathPoints)由清扫参数统一管理,
    //      这里 enable/restore 会冲掉清扫参数,故清扫中跳过
    bool navigateToPoint(const Waypoint &wp, int index, int total)
    {
        ROS_INFO("Navigating to %s (%d/%d)", wp.name.c_str(), index + 1, total);

        bool transit_activated = false;
        if (!reverse_param_modified_)
        {
            enableTransitSpeedForLocalPlanner(); // 单点导航(区域2入口/区域4)提速
            transit_activated = true;
        }

        bool ok = false;
        for (int retry = 0; retry <= max_retries_; ++retry)
        {
            if (retry == 1)
                clearCostmaps();
            if (retry == 2)
            {
                rotateRecovery();
                clearCostmaps();
            }

            if (navigateToPointSimple(wp, "RetryNav"))
            {
                ok = true;
                break;
            }
            if (isWithinTolerance(wp))
            {
                ok = true;
                break;
            }
        }

        if (transit_activated)
            restoreLocalPlannerParams();
        if (!ok)
            ROS_WARN("[NAV_CONTINUE_FAIL] %s failed after retries", wp.name.c_str());
        return ok;
    }

    // 快速通过点 + 重试
    bool navigateThroughPoint(const Waypoint &wp, int index, int total)
    {
        ROS_INFO("Passing through %s (%d/%d)", wp.name.c_str(), index + 1, total);

        for (int retry = 0; retry <= max_retries_; ++retry)
        {
            if (retry == 1)
                clearCostmaps();
            if (retry == 2)
                clearCostmaps();

            if (navigateThroughPointSimple(wp, "PassNav"))
                return true;
            if (isWithinPassTolerance(wp))
                return true;
        }

        ROS_WARN("[PASS_CONTINUE_FAIL] %s failed after retries", wp.name.c_str());
        return false;
    }

    // ==================== [MOD] 连续路径无停顿执行(核心丝滑逻辑) ====================
    // 逐个下发路径点:当前点进入容差(或超时/失败)后,立即连发下一个 goal,
    // 不取消、不停顿,机器人连续转弯通过中间点。
    // [MOD] 关键优化:
    //   - 中间点默认不锁朝向(no_yaw_midpoints):move_base 不会为中间点旋转,直接朝位置走,
    //     消除"到中心点前反复左右摆头"的问题
    //   - lock_yaw_from_end:末尾 N 个点按目标 yaw 导航(默认 1=只锁最后一点);
    //     传入 2 时,倒数第 2 个点(如指定朝向的中心点)也锁朝向
    //   - locked_mid_tolerance:锁朝向中间点(如中心点)的通过容差,0=用 mid_tolerance;
    //     中心点只是"经过",放大容差可更快滑过
    //   - 中间点/最后点容差可独立指定:入口点用宽松容差(0.25)快速滑入,清扫末点用严容差
    bool runContinuousPassPathNoStop(const std::vector<Waypoint> &path,
                                     const std::string &tag,
                                     bool reverse_mode,
                                     double timeout_per_point = NAV_PASS_TIMEOUT,
                                     double mid_tolerance = NAV_PASS_TOLERANCE,
                                     double last_tolerance = NAV_ENTRY_TOLERANCE,
                                     bool no_yaw_midpoints = true,
                                     int lock_yaw_from_end = 1,
                                     double locked_mid_tolerance = 0.0)
    {
        if (path.empty())
            return true;

        if (reverse_mode)
            enableReverseForLocalPlanner();

        ROS_INFO("[%s] Continuous path start, points=%zu", tag.c_str(), path.size());

        auto sendCurrent = [&](size_t i)
        {
            // 末尾 lock_yaw_from_end 个点按目标 yaw;其余中间点不锁朝向
            if (no_yaw_midpoints && (i + lock_yaw_from_end < path.size()))
                sendMoveBaseGoalNoWaitNoYaw(path[i]);
            else
                sendMoveBaseGoalNoWait(path[i]);
        };

        size_t idx = 0;
        sendCurrent(idx);

        ros::Time point_start = ros::Time::now();
        ros::Rate rate(30);

        while (ros::ok() && idx < path.size())
        {
            ros::spinOnce();

            const Waypoint &wp = path[idx];
            bool last = (idx + 1 >= path.size());
            double dist = calculateDistance(current_x_, current_y_, wp.x, wp.y);
            double tolerance = last ? last_tolerance : mid_tolerance;

            // [MOD] 锁朝向的中间点(如指定朝向的中心点)用更宽容差,快速滑过不停顿
            if (!last && locked_mid_tolerance > 0.0 &&
                (idx + lock_yaw_from_end == path.size()))
            {
                tolerance = locked_mid_tolerance;
            }

            // 达到容差:直接切下一个点(最后一个点则收尾)
            if (dist <= tolerance)
            {
                ROS_INFO("[%s] pass %s %zu/%zu dist=%.3f tol=%.3f",
                         tag.c_str(), wp.name.c_str(), idx + 1, path.size(), dist, tolerance);

                idx++;
                if (idx >= path.size())
                {
                    move_base_.cancelGoal();
                    stopRobot();
                    if (reverse_mode)
                        restoreLocalPlannerParams();
                    return true;
                }

                sendCurrent(idx);
                point_start = ros::Time::now();
            }

            // 单点超时:不阻塞,跳转到下一点
            if ((ros::Time::now() - point_start).toSec() > timeout_per_point)
            {
                ROS_WARN("[%s] timeout at %s %zu/%zu dist=%.3f, switch next",
                         tag.c_str(), wp.name.c_str(), idx + 1, path.size(), dist);

                idx++;
                if (idx >= path.size())
                {
                    move_base_.cancelGoal();
                    stopRobot();
                    if (reverse_mode)
                        restoreLocalPlannerParams();
                    return true;
                }

                sendCurrent(idx);
                point_start = ros::Time::now();
            }

            // 状态失败:不阻塞,跳转到下一点
            actionlib::SimpleClientGoalState state = move_base_.getState();
            if (state == actionlib::SimpleClientGoalState::ABORTED ||
                state == actionlib::SimpleClientGoalState::REJECTED ||
                state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[%s] state fail at %s %zu/%zu state=%s, switch next",
                         tag.c_str(), wp.name.c_str(), idx + 1, path.size(), state.toString().c_str());

                idx++;
                if (idx >= path.size())
                {
                    move_base_.cancelGoal();
                    stopRobot();
                    if (reverse_mode)
                        restoreLocalPlannerParams();
                    return true;
                }

                sendCurrent(idx);
                point_start = ros::Time::now();
            }

            rate.sleep();
        }

        move_base_.cancelGoal();
        stopRobot();
        if (reverse_mode)
            restoreLocalPlannerParams();
        return true;
    }

    // ==================== planner 参数设置(与第一份代码一致的纯参数服务器方式) ====================
    // 说明:不引入 dynamic_reconfigure 依赖,保证与启动脚本/CMakeLists 完全兼容。
    //       注:move_base 局部规划器参数实际由 dynamic_reconfigure 管理,运行期 set 未必实时生效,
    //       若后续需要真正热更新,再自行添加 dynamic_reconfigure 依赖即可。
    void setPlannerDoubleParam(const std::string &planner, const std::string &name, double value)
    {
        ros::param::set("/move_base/" + planner + "/" + name, value);
    }

    void setPlannerBoolParam(const std::string &planner, const std::string &name, bool value)
    {
        ros::param::set("/move_base/" + planner + "/" + name, value);
    }

    // 备份 move_base 局部规划器原参数(清扫提速 / 转移提速共用,保证 restore 恢复原始值)
    void backupPlannerParams()
    {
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

        // 备份角速度/角加速度参数
        nh_.param("/move_base/DWAPlannerROS/max_vel_theta", backup_dwa_max_vel_theta_, 1.0);
        nh_.param("/move_base/DWAPlannerROS/min_vel_theta", backup_dwa_min_vel_theta_, -1.0);
        nh_.param("/move_base/DWAPlannerROS/acc_lim_theta", backup_dwa_acc_lim_theta_, 3.2);
        nh_.param("/move_base/TrajectoryPlannerROS/max_vel_theta", backup_traj_max_vel_theta_, 1.0);
        nh_.param("/move_base/TrajectoryPlannerROS/min_vel_theta", backup_traj_min_vel_theta_, -1.0);
        nh_.param("/move_base/TrajectoryPlannerROS/acc_lim_theta", backup_traj_acc_lim_theta_, 3.2);
        nh_.param("/move_base/TebLocalPlannerROS/max_vel_theta", backup_teb_max_vel_theta_, 1.0);
        nh_.param("/move_base/TebLocalPlannerROS/acc_lim_theta", backup_teb_acc_lim_theta_, 3.2);
    }

    // 开启倒车 + 提速(清扫路径执行期间临时生效,结束后自动恢复)
    void enableReverseForLocalPlanner()
    {
        if (reverse_param_modified_)
            return;

        backupPlannerParams();

        const double v = NAV_CLEAN_LINEAR_MAX;
        const double v_back = std::fabs(NAV_CLEAN_LINEAR_MIN); // [MOD] 倒车速度绝对值
        const double acc = NAV_CLEAN_ACC;
        const double w_max = NAV_THETA_MAX;
        const double w_acc = NAV_THETA_ACC;

        // 速度参数(DWA)
        setPlannerDoubleParam("DWAPlannerROS", "min_vel_x", NAV_CLEAN_LINEAR_MIN);
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("DWAPlannerROS", "max_trans_vel", v);
        setPlannerDoubleParam("DWAPlannerROS", "escape_vel", NAV_CLEAN_LINEAR_MIN);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_x", acc);

        // 速度参数(Trajectory)
        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_x", NAV_CLEAN_LINEAR_MIN);
        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_x", acc);

        // 速度参数(TEB,允许倒车,倒车速度独立于前进速度)
        setPlannerBoolParam("TebLocalPlannerROS", "allow_backward_motion", true);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x_backwards", v_back);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_x", acc);

        // [MOD] 角速度/角加速度参数:转向已调温和,避免倒车转向过冲
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("DWAPlannerROS", "min_vel_theta", -w_max);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_theta", w_acc);

        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_theta", -w_max);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_theta", w_acc);

        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_theta", w_acc);

        reverse_param_modified_ = true;
        ROS_WARN("[REVERSE] speed set v=%.2f vback=%.2f acc=%.2f w=%.2f wacc=%.2f (param server)",
                 v, v_back, acc, w_max, w_acc);
    }

    // [MOD] 转移段提速:区域间移动/单点导航使用独立速度参数(允许倒车,倒车速度 NAV_TRANSIT_LINEAR_MIN)
    void enableTransitSpeedForLocalPlanner()
    {
        if (reverse_param_modified_)
            return;

        backupPlannerParams();

        const double v = NAV_TRANSIT_LINEAR_MAX;
        const double v_min = NAV_TRANSIT_LINEAR_MIN;             // 负值,如 -4.0
        const double v_back = std::fabs(NAV_TRANSIT_LINEAR_MIN); // 倒车速度绝对值,如 4.0
        const double acc = NAV_TRANSIT_ACC;
        const double w_max = NAV_TRANSIT_THETA_MAX;
        const double w_acc = NAV_TRANSIT_THETA_ACC;

        // DWA
        setPlannerDoubleParam("DWAPlannerROS", "min_vel_x", v_min);
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("DWAPlannerROS", "max_trans_vel", v);
        setPlannerDoubleParam("DWAPlannerROS", "escape_vel", v_min);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_x", acc);
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("DWAPlannerROS", "min_vel_theta", -w_max);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_theta", w_acc);

        // Trajectory
        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_x", v_min);
        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_x", acc);
        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_theta", -w_max);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_theta", w_acc);

        // TEB(允许倒车)
        setPlannerBoolParam("TebLocalPlannerROS", "allow_backward_motion", true);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x_backwards", v_back);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_x", acc);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_theta", w_acc);

        reverse_param_modified_ = true;
        ROS_WARN("[TRANSIT] speed set v=%.2f vmin=%.2f acc=%.2f w=%.2f wacc=%.2f",
                 v, v_min, acc, w_max, w_acc);
    }

    // [v7] 前往区域4 专用速度:线速度单独提到 6.0(倒车/角速度沿用转移套)
    void enableFinalSpeedForLocalPlanner()
    {
        if (reverse_param_modified_)
            return;

        backupPlannerParams();

        const double v = NAV_FINAL_LINEAR_MAX;       // 6.0
        const double v_min = NAV_TRANSIT_LINEAR_MIN; // 倒车沿用 -4.0
        const double v_back = std::fabs(v_min);
        const double acc = NAV_TRANSIT_ACC;
        const double w_max = NAV_TRANSIT_THETA_MAX;
        const double w_acc = NAV_TRANSIT_THETA_ACC;

        // DWA
        setPlannerDoubleParam("DWAPlannerROS", "min_vel_x", v_min);
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("DWAPlannerROS", "max_trans_vel", v);
        setPlannerDoubleParam("DWAPlannerROS", "escape_vel", v_min);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_x", acc);
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("DWAPlannerROS", "min_vel_theta", -w_max);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_theta", w_acc);

        // Trajectory
        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_x", v_min);
        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_x", acc);
        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_theta", -w_max);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_theta", w_acc);

        // TEB(允许倒车)
        setPlannerBoolParam("TebLocalPlannerROS", "allow_backward_motion", true);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x", v);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x_backwards", v_back);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_x", acc);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_theta", w_max);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_theta", w_acc);

        reverse_param_modified_ = true;
        ROS_WARN("[FINAL] to Region4 speed v=%.2f (acc=%.2f w=%.2f wacc=%.2f)",
                 v, acc, w_max, w_acc);
    }

    void restoreLocalPlannerParams()
    {
        if (!reverse_param_modified_)
            return;

        setPlannerDoubleParam("DWAPlannerROS", "min_vel_x", backup_min_vel_x_);
        setPlannerDoubleParam("DWAPlannerROS", "escape_vel", backup_escape_vel_);
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_x", backup_dwa_max_vel_x_);
        setPlannerDoubleParam("DWAPlannerROS", "max_trans_vel", backup_dwa_max_trans_vel_);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_x", backup_dwa_acc_lim_x_);

        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_x", backup_traj_min_vel_x_);
        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_x", backup_traj_max_vel_x_);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_x", backup_traj_acc_lim_x_);

        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x", backup_teb_max_vel_x_);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_x", backup_teb_acc_lim_x_);
        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_x_backwards", backup_teb_max_vel_x_backwards_);
        setPlannerBoolParam("TebLocalPlannerROS", "allow_backward_motion", backup_teb_allow_backward_motion_);

        // [MOD] 恢复角速度/角加速度参数
        setPlannerDoubleParam("DWAPlannerROS", "max_vel_theta", backup_dwa_max_vel_theta_);
        setPlannerDoubleParam("DWAPlannerROS", "min_vel_theta", backup_dwa_min_vel_theta_);
        setPlannerDoubleParam("DWAPlannerROS", "acc_lim_theta", backup_dwa_acc_lim_theta_);

        setPlannerDoubleParam("TrajectoryPlannerROS", "max_vel_theta", backup_traj_max_vel_theta_);
        setPlannerDoubleParam("TrajectoryPlannerROS", "min_vel_theta", backup_traj_min_vel_theta_);
        setPlannerDoubleParam("TrajectoryPlannerROS", "acc_lim_theta", backup_traj_acc_lim_theta_);

        setPlannerDoubleParam("TebLocalPlannerROS", "max_vel_theta", backup_teb_max_vel_theta_);
        setPlannerDoubleParam("TebLocalPlannerROS", "acc_lim_theta", backup_teb_acc_lim_theta_);

        reverse_param_modified_ = false;
        ROS_WARN("[REVERSE] planner params restored");
    }

    // ==================== 逐点执行清扫路径(带重试;失败继续,保证流程丝滑) ====================
    bool runPathPoints(const std::vector<Waypoint> &path, const std::string &tag)
    {
        if (path.empty())
            return true;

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
                ROS_WARN("[RUN_PATH_CONTINUE] %s failed at %s index=%zu/%zu",
                         tag.c_str(), wp.name.c_str(), i + 1, path.size());
            }

            ros::Duration(wait_between_).sleep();
        }

        restoreLocalPlannerParams();
        return true;
    }

    // ==================== 弓字形清扫(逐点精确版) ====================
    // [v3] 对标参考版:每点 navigateToPointSimple(0.12m 到位 + 停稳 + 锁yaw),
    //      姿态对准再走下一段,消除"后退过多/转角过多"的偏移积累。
    //      清扫期间开启倒车/提速参数(reverse_mode),结束自动恢复。
    bool bowPathForRegion1()
    {
        ROS_INFO("[BOWPATH_REGION1] Start 5-point path (yaw=0)");
        bool ok = runPathPoints(region1_path_points_, "Region1Path");
        if (!ok)
            ROS_WARN("[BOWPATH_REGION1] path failed");
        ROS_INFO("[BOWPATH_REGION1] finished");
        return ok;
    }

    bool bowPathForRegion2()
    {
        ROS_INFO("[BOWPATH_REGION2] Start 5-point path");
        bool ok = runPathPoints(region2_path_points_, "Region2Path");
        if (!ok)
            ROS_WARN("[BOWPATH_REGION2] path failed");
        ROS_INFO("[BOWPATH_REGION2] finished");
        return ok;
    }

    bool bowPathForRegion3()
    {
        ROS_INFO("[BOWPATH_REGION3] Start 5-point path (yaw=1.558)");
        bool ok = runPathPoints(region3_path_points_, "Region3Path");
        if (!ok)
            ROS_WARN("[BOWPATH_REGION3] path failed");
        ROS_INFO("[BOWPATH_REGION3] finished");
        return ok;
    }

    bool bowPathForRegion1New()
    {
        ROS_INFO("[BOWPATH_REGION1_NEW] Start new 4-point path (yaw=-1.558)");
        bool ok = runPathPoints(new_region1_clean_points_, "Region1NewPath");
        if (!ok)
            ROS_WARN("[BOWPATH_REGION1_NEW] path failed");
        ROS_INFO("[BOWPATH_REGION1_NEW] finished");
        return ok;
    }

    bool bowPathForRegion3New()
    {
        ROS_INFO("[BOWPATH_REGION3_NEW] Start new 5-point path (yaw=1.55)");
        bool ok = runPathPoints(new_region3_clean_points_, "Region3NewPath");
        if (!ok)
            ROS_WARN("[BOWPATH_REGION3_NEW] path failed");
        ROS_INFO("[BOWPATH_REGION3_NEW] finished");
        return ok;
    }

    // ==================== 连续转移(核心丝滑:途径点/中心点/入口点连发) ====================
    // [MOD] 转移段:中间点(途径点/中心点)默认不锁朝向、快速通过,避免摆头;
    //       入口点是清扫覆盖点,必须精确到位并锁清扫朝向(作为连续路径终点)。
    //       lock_yaw_from_end=2 时中心点也按目标 yaw 导航;
    //       locked_mid_tolerance 用于放大中心点(锁朝向中间点)的通过容差。
    bool continuousToEntry(const std::vector<Waypoint> &via_points, const Waypoint &entry,
                           const std::string &tag, int lock_yaw_from_end = 1,
                           double locked_mid_tolerance = 0.0,
                           bool use_final_speed = false) // [v7] true=前往区域4 的 6.0 速度
    {
        if (use_final_speed)
            enableFinalSpeedForLocalPlanner();
        else
            enableTransitSpeedForLocalPlanner(); // 转移段提速(NAV_TRANSIT_* 参数)

        std::vector<Waypoint> path = via_points;
        path.push_back(entry); // 入口:终点(精确 + 目标 yaw)
        bool ok = runContinuousPassPathNoStop(path, tag, false, NAV_PASS_TIMEOUT,
                                              NAV_PASS_TOLERANCE, NAV_ENTRY_TOLERANCE,
                                              true, lock_yaw_from_end, locked_mid_tolerance);

        restoreLocalPlannerParams(); // 恢复原参数
        return ok;
    }

    // ==================== 主流程(访问顺序与第一份代码完全一致) ====================
    // 注意:is_navigating_ 由 triggerCallback 通过 CAS 置位后才启动本线程,
    //       因此这里不能再检查该标志(否则线程会立即返回,按G无反应)。
    void startNavigation()
    {
        ROS_INFO("[NAVIGATION] ===== Starting Navigation =====");

        // ---- 1. 导航到区域2并执行清扫 ----
        Waypoint wp_region2 = waypoints_[1];
        if (!navigateToPoint(wp_region2, 0, 1))
        {
            ROS_ERROR("[NAVIGATION] Failed to reach Region2");
            finishNavigation();
            return;
        }
        alignToTargetYawLoose(wp_region2.yaw);
        bowPathForRegion2();

        // ---- 2. 根据 AprilTag ID 决定后续访问顺序 ----
        int final_tag_id = detected_tag_id_.load();
        ROS_INFO("[NAVIGATION] Detected AprilTag ID: %d", final_tag_id);

        if (final_tag_id == 3)
        {
            // ===== ID=3: 区域3(新) -> 区域1(原有) -> 区域4(yaw=0) =====
            ROS_INFO("[NAVIGATION] ID=3: Region3(New) -> Region1(Old) -> Region4(yaw=0)");

            // 2.1 从区域2到区域3:连续通过 中间点 -> 区域3新入口 (不停顿)
            Waypoint wp3_new_entry;
            wp3_new_entry.name = "Region3 New Entry";
            wp3_new_entry.x = 0.28;
            wp3_new_entry.y = 1.58;
            wp3_new_entry.yaw = 1.54;

            std::vector<Waypoint> via_r3;
            via_r3.push_back(mid_center_to_r3_);
            continuousToEntry(via_r3, wp3_new_entry, "R2ToR3_Entry");
            bowPathForRegion3New(); // [v3] 逐点精确清扫(入口已由转移精确到达)

            // 2.2 从区域3到区域1:连续通过 中心点(2.32) -> 区域1入口(1.8,0.5,1.5)
            //     [v5] 删除过渡点(实测表现不好),中心点即过渡点;
            //          方案B:入口以 1.5 姿态到达,到达后 Loose(20°)快速带过转至 0
            Waypoint wp1_old_entry;
            wp1_old_entry.name = "Region1 Old Entry";
            wp1_old_entry.x = 1.8;
            wp1_old_entry.y = 0.46;
            wp1_old_entry.yaw = 1.5; // 方案B:仍以 1.5 姿态到达

            std::vector<Waypoint> via_r1;
            Waypoint center_custom = center_point_;
            center_custom.yaw = 2.32; // 中心点作为过渡(锁朝向,容差放大滑过)
            via_r1.push_back(center_custom);

            // lock_yaw_from_end=2:中心点(2.32)与入口(1.5)锁朝向;中心点容差放大滑过
            continuousToEntry(via_r1, wp1_old_entry, "R3ToR1_Entry", 2, NAV_CENTER_TOLERANCE);
            // 方案B:入口到达后 Loose(20°)快速带过转至 0,再进清扫
            alignToTargetYawLoose(0.0, NAV_ALIGN_LOOSE_DEG);
            bowPathForRegion1(); // 逐点精确清扫(yaw=0)

            // 2.3 前往区域4 (yaw=0):清扫末点无缝滑入转移,不停顿
            Waypoint wp4_final;
            wp4_final.name = "Region4 Final";
            wp4_final.x = 0.04;
            wp4_final.y = -0.15;
            wp4_final.yaw = 0.0;

            std::vector<Waypoint> via_r4;                                 // 空:从当前位置(清扫末点)直接滑向区域4
            continuousToEntry(via_r4, wp4_final, "R1ToR4", 1, 0.0, true); // [v7] 6.0 m/s
            ROS_INFO("[NAVIGATION] Reached Region4 - Navigation Complete!");
        }
        else if (final_tag_id == 1)
        {
            // ===== ID=1: 区域1(新) -> 区域3(原有) -> 区域4(yaw=1.558) =====
            ROS_INFO("[NAVIGATION] ID=1: Region1(New) -> Region3(Old) -> Region4(yaw=1.558)");

            // 2.1 从区域2到区域1:连续通过 中间点 -> 区域1新入口 (不停顿)
            Waypoint wp1_new_entry;
            wp1_new_entry.name = "Region1 New Entry";
            wp1_new_entry.x = 2.435;
            wp1_new_entry.y = 0.018;
            wp1_new_entry.yaw = -1.558;

            std::vector<Waypoint> via_r1;
            via_r1.push_back(mid_center_to_r1_);
            continuousToEntry(via_r1, wp1_new_entry, "R2ToR1_Entry");
            bowPathForRegion1New(); // [v3] 逐点精确清扫

            // 2.2 从区域1到区域3:连续通过 中心点(朝向-0.8,宽容差) -> 区域3入口(0.68,1.572,0)
            //     [v7] 照抄"区域3→区域1"的形式:中心点锁朝向+容差放大滑过,
            //          入口到达后原地旋转至 1.55 再进清扫
            //     [v9] 入口改为 (0.75, 1.572, 0)
            Waypoint wp3_old_entry;
            wp3_old_entry.name = "Region3 Old Entry";
            wp3_old_entry.x = 0.78; // [v9] 由 0.68 改为 0.75
            wp3_old_entry.y = 1.572;
            wp3_old_entry.yaw = 0.0; // 到达区域3入口时朝向 0

            std::vector<Waypoint> via_r3;
            Waypoint center_neg08 = center_point_;
            center_neg08.yaw = -0.8; // 中心点朝向 -0.8(锁,容差放大滑过)
            via_r3.push_back(center_neg08);

            // lock_yaw_from_end=2:中心点(-0.8)与入口(0)锁朝向;中心点容差 0.70 快速滑过
            continuousToEntry(via_r3, wp3_old_entry, "R1ToR3_Entry", 2, NAV_CENTER_TOLERANCE_WIDE);
            // 原地旋转至朝向 1.55(与区域3清扫 yaw 一致),再开始清扫
            alignToTargetYaw(1.55, NAV_ALIGN_TIGHT_DEG);
            bowPathForRegion3(); // 逐点精确清扫

            // 2.3 前往区域4 (yaw=1.558):清扫末点无缝滑入转移,不停顿
            Waypoint wp4_final;
            wp4_final.name = "Region4 Final";
            wp4_final.x = 0.04;
            wp4_final.y = -0.15;
            wp4_final.yaw = 1.558;

            std::vector<Waypoint> via_r4;
            continuousToEntry(via_r4, wp4_final, "R3ToR4", 1, 0.0, true); // [v7] 6.0 m/s
            ROS_INFO("[NAVIGATION] Reached Region4 - Navigation Complete!");
        }
        else
        {
            // ===== 默认:ID=3 的行为(入口坐标不同) =====
            ROS_WARN("[NAVIGATION] No valid tag, using default (ID=3 behavior)");

            // 从区域2到区域3:连续通过 中间点 -> 区域3新入口
            Waypoint wp3_new_entry;
            wp3_new_entry.name = "Region3 New Entry";
            wp3_new_entry.x = 0.18447;
            wp3_new_entry.y = 2.30;
            wp3_new_entry.yaw = 1.55; // [MOD] 修正:入口 yaw 与清扫朝向一致(原 -3.116 导致额外旋转)

            std::vector<Waypoint> via_r3;
            via_r3.push_back(mid_center_to_r3_);
            continuousToEntry(via_r3, wp3_new_entry, "R2ToR3_Entry");
            bowPathForRegion3New(); // [v3] 逐点精确清扫

            // 从区域3到区域1:连续通过 中心点(yaw=0) -> 区域1旧入口
            Waypoint wp1_old_entry;
            wp1_old_entry.name = "Region1 Old Entry";
            wp1_old_entry.x = 1.93;
            wp1_old_entry.y = 0.60;
            wp1_old_entry.yaw = 0.0; // [MOD] 修正:入口 yaw 与清扫朝向一致(原 -1.5708 导致额外旋转)

            std::vector<Waypoint> via_r1;
            Waypoint center_yaw0 = center_point_;
            center_yaw0.yaw = 0.0;
            via_r1.push_back(center_yaw0);
            continuousToEntry(via_r1, wp1_old_entry, "R3ToR1_Entry");
            bowPathForRegion1(); // [v3] 逐点精确清扫

            // 前往区域4 (yaw=0):清扫末点无缝滑入转移,不停顿
            Waypoint wp4_final;
            wp4_final.name = "Region4 Final";
            wp4_final.x = 0.04;
            wp4_final.y = -0.15;
            wp4_final.yaw = 0.0;

            std::vector<Waypoint> via_r4;
            continuousToEntry(via_r4, wp4_final, "R1ToR4", 1, 0.0, true); // [v7] 6.0 m/s
            ROS_INFO("[NAVIGATION] Reached Region4 - Navigation Complete!");
        }

        finishNavigation();
    }

    // 统一收尾:取消 goal、停车、恢复 planner 参数
    void finishNavigation()
    {
        ROS_INFO("[NAVIGATION] ===== Navigation Complete! =====");
        move_base_.cancelGoal();
        stopRobot();
        restoreLocalPlannerParams();
        is_navigating_ = false;
    }

private:
    ros::NodeHandle nh_;
    MoveBaseClient move_base_;

    ros::Publisher cmd_vel_pub_;
    ros::ServiceClient clear_costmap_client_;

    ros::Subscriber odom_sub_;
    ros::Subscriber key_sub_;
    ros::Subscriber trigger_sub_;
    ros::Subscriber apriltag_sub_;

    std::vector<Waypoint> waypoints_;
    Waypoint center_point_;
    Waypoint mid_center_to_r1_;
    Waypoint mid_center_to_r3_;
    Waypoint region1_entry_;

    std::vector<Waypoint> region1_path_points_;
    std::vector<Waypoint> region2_path_points_;
    std::vector<Waypoint> region3_path_points_;

    std::vector<Waypoint> new_region1_clean_points_;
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

    std::atomic<int> detected_tag_id_;

    // 倒车/提速参数备份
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
    // [MOD] 角速度/角加速度备份
    double backup_dwa_max_vel_theta_ = 1.0;
    double backup_dwa_min_vel_theta_ = -1.0;
    double backup_dwa_acc_lim_theta_ = 3.2;
    double backup_traj_max_vel_theta_ = 1.0;
    double backup_traj_min_vel_theta_ = -1.0;
    double backup_traj_acc_lim_theta_ = 3.2;
    double backup_teb_max_vel_theta_ = 1.0;
    double backup_teb_acc_lim_theta_ = 3.2;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "navigation_demo");
    ros::NodeHandle nh;

    double wait_between = nh.param("wait_between_seconds", NAV_WAIT_BETWEEN);
    double goal_timeout = nh.param("goal_timeout", 15.0);

    NavigationController controller(wait_between, goal_timeout);
    ROS_INFO("Navigation node started, waiting for trigger signal...");
    ros::spin();
    return 0;
}