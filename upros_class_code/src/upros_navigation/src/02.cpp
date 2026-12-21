// ============================================================
// 02.cpp —— W2U 最小导航示例：出发点 → 区域2 → 区域3 → 回出发点
// ============================================================
// 【这个文件是干什么的】
//   只保留最核心的一条链路：按键盘 g → 机器人依次走到 3 个点 → 结束。
//   故意不写：AprilTag 识别、清扫弓字形、新旧入口、速度切换、PD 旋转、
//             连续路径连发、重试恢复……这些以后需要再一层层往上加。
//
// 【你怎么用】
//   1. 改坐标：只改下面 "点位配置区" 的 3 个 const Waypoint。
//   2. 编译：cd ~/upros_class_code && catkin_make --pkg upros_navigation
//   3. 运行：./auto_02.sh，然后在导航终端按 g。
//
// 【坐标单位】
//   x/y 单位米，都是 map 坐标系；yaw 单位弧度（0 = 朝 +x 方向）。
// ============================================================

// ==================== 宏清理（放在所有 include 之前） ====================
#ifdef size
#undef size
#endif
#ifdef new
#undef new
#endif
#include <new>

// ==================== 标准库 ====================
#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <thread>
#include <atomic>

// ==================== ROS ====================
#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf/transform_datatypes.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/String.h>

typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

// ==================== 导航参数 ====================
#define GOAL_TOLERANCE   0.20   // 到位容差（米）：距离目标小于它就认为到了
#define GOAL_TIMEOUT     30.0   // 单点超时（秒）：超过就放弃这个点，走下一个
#define STOP_BETWEEN     0.1    // 每到一个点后停留（秒），方便你观察

// 航点结构
struct Waypoint
{
    std::string name;
    double x;
    double y;
    double yaw;
};

// ==================== ★★★ 点位配置区：你主要改这里 ★★★ ====================
// 顺序：出发点 → 区域2 → 区域3 → 回到出发点
// 想加/减站点，到 startNavigation() 里改 route_ 的 push_back 顺序即可。

// ① 出发点（跑完要回到的位置）
//    当前填的是之前流程的终点"区域4"(0.04, -0.15)，那是实测可到达的点。
//    如果你的机器人开机位置不是这里，改这一行的 x/y/yaw。
const Waypoint HOME = {"Start", 0.04, -0.15, 0.0};

// ② 区域2
const Waypoint P2 = {"R2", 1.753, 1.88, 0.0};
//  区域2 弓字形清扫点（从下往上，左右折返）
const Waypoint R2_SWEEP[] = {
    {"R2_1", 2.40, 1.832, 0.0},
    {"R2_2", 1.87, 2.055, 0.0},
    {"R2_3", 2.40, 2.055, 0.0},
    {"R2_4", 1.87, 2.280, 0.0},
    {"R2_5", 2.36, 2.280, 0.0},
};
const int R2_SWEEP_N = sizeof(R2_SWEEP) / sizeof(R2_SWEEP[0]);  // 自动算点数=5


// ③ 区域3
const Waypoint P3 = {"R3", 0.18447, 2.30, 1.55};
// ============================================================

//  区域3 弓字形清扫点（新扫，从右往左，上下折返，yaw=1.55）
const Waypoint R3_SWEEP[] = {
    {"R3_1", 0.215, 2.180, 1.55},
    {"R3_2", 0.395, 1.550, 1.55},
    {"R3_3", 0.437, 2.180, 1.55},
    {"R3_4", 0.585, 1.550, 1.55},
    {"R3_5", 0.629, 2.180, 1.55},
};
const int R3_SWEEP_N = sizeof(R3_SWEEP) / sizeof(R3_SWEEP[0]);

// 区域1 弓字形清扫点（旧扫，从上往下，左右折返，yaw=0）
const Waypoint R1_SWEEP[] = {
    {"R1_1", 2.45, 0.50, 0.0},
    {"R1_2", 1.83, 0.27, 0.0},
    {"R1_3", 2.45, 0.26, 0.0},
    {"R1_4", 1.83, 0.02, 0.0},
    {"R1_5", 2.45, 0.02, 0.0},
};
const int R1_SWEEP_N = sizeof(R1_SWEEP) / sizeof(R1_SWEEP[0]);



class NavigationController
{
public:
    NavigationController()
        : move_base_("move_base", true),
          is_navigating_(false),
          current_x_(0.0),
          current_y_(0.0)
    {
        ROS_INFO("Waiting for move_base action server...");
        move_base_.waitForServer();
        ROS_INFO("Connected to move_base");

        odom_sub_    = nh_.subscribe("/odom", 20, &NavigationController::odomCallback, this);
        trigger_sub_ = nh_.subscribe("auto_slam", 10, &NavigationController::triggerCallback, this);
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);

        // 路线表：想调整顺序或增减站点，改这里
        route_.push_back(P2);
        route_.push_back(P3);
        route_.push_back(HOME);
    }

    // 从里程计读当前位置（map 系下的 x/y）
    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
    {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
    }

    // 按 g 后 voice_controller 发来 auto_slam，这里启动导航线程
    void triggerCallback(const std_msgs::String::ConstPtr &msg)
    {
        ROS_INFO("[02] Received trigger: %s", msg->data.c_str());
        bool expected = false;
        if (is_navigating_.compare_exchange_strong(expected, true))
        {
            std::thread t(&NavigationController::startNavigation, this);
            t.detach();
        }
        else
        {
            ROS_WARN("[02] Navigation already running, ignore.");
        }
    }

private:
    double distance(double x1, double y1, double x2, double y2)
    {
        return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
    }

    void stopRobot()
    {
        geometry_msgs::Twist stop;
        cmd_vel_pub_.publish(stop);
    }

    // 把一个航点发给 move_base（frame_id = map）
    void sendGoal(const Waypoint &wp)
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

    // 走到单个点：到位返回 true，超时/失败返回 false
    bool navigateTo(const Waypoint &wp, int index, int total)
    {
        ROS_INFO("[02] (%d/%d) -> %s (%.3f, %.3f, yaw=%.3f)",
                 index, total, wp.name.c_str(), wp.x, wp.y, wp.yaw);

        sendGoal(wp);

        ros::Time start = ros::Time::now();
        ros::Rate rate(15);

        while (ros::ok())
        {
            ros::spinOnce();

            double dist = distance(current_x_, current_y_, wp.x, wp.y);
            double elapsed = (ros::Time::now() - start).toSec();

            // 到位：自己算距离，比等 move_base 的 SUCCEEDED 更及时
            if (dist <= GOAL_TOLERANCE)
            {
                ROS_INFO("[02] REACHED %s dist=%.3f", wp.name.c_str(), dist);
                move_base_.cancelGoal();
                stopRobot();
                return true;
            }

            // 超时：不卡死，跳到下一个点
            if (elapsed > GOAL_TIMEOUT)
            {
                ROS_WARN("[02] TIMEOUT %s dist=%.3f elapsed=%.1fs",
                         wp.name.c_str(), dist, elapsed);
                move_base_.cancelGoal();
                stopRobot();
                return false;
            }

            // move_base 自己报告成功
            actionlib::SimpleClientGoalState state = move_base_.getState();
            if (state == actionlib::SimpleClientGoalState::SUCCEEDED)
            {
                ROS_INFO("[02] SUCCEEDED %s dist=%.3f", wp.name.c_str(), dist);
                stopRobot();
                return true;
            }
            if (state == actionlib::SimpleClientGoalState::ABORTED ||
                state == actionlib::SimpleClientGoalState::REJECTED ||
                state == actionlib::SimpleClientGoalState::RECALLED)
            {
                ROS_WARN("[02] STATE_FAIL %s state=%s dist=%.3f",
                         wp.name.c_str(), state.toString().c_str(), dist);
                move_base_.cancelGoal();
                stopRobot();
                return false;
            }

            rate.sleep();
        }
        return false;
    }

    // 主流程：按顺序走完 route_ 里所有点
    void startNavigation()
    {
        ROS_INFO("[02] ===== START -> P2 -> P3 -> HOME =====");

        // 1. 到区域2入口
        navigateTo(P2, 1, 3);
        ros::Duration(STOP_BETWEEN).sleep();

        // 2. 区域2 横扫
        for (int i = 0; i < R2_SWEEP_N; ++i)
        {
            navigateTo(R2_SWEEP[i], i + 1, R2_SWEEP_N);
            ros::Duration(STOP_BETWEEN).sleep();
        }

        // 3. 到区域3入口
        navigateTo(P3, 1, 1);
        ros::Duration(STOP_BETWEEN).sleep();

        // ★★★ 4. 新增：区域3 竖扫（清扫整个区域3）★★★
        for (int i = 0; i < R3_SWEEP_N; ++i)
        {
            navigateTo(R3_SWEEP[i], i + 1, R3_SWEEP_N);
            ros::Duration(STOP_BETWEEN).sleep();
        }

        // ★★★ 5. 新增：到区域1 + 横扫 ★★★
        // 原版这里有个"区域1旧入口"(1.93, 0.60)。简单起见先直接扫，
        // 让 move_base 自己从区域3规划过去；若跨区卡住，再单独加入口点。
        for (int i = 0; i < R1_SWEEP_N; ++i)
        {
            navigateTo(R1_SWEEP[i], i + 1, R1_SWEEP_N);
            ros::Duration(STOP_BETWEEN).sleep();
        }

        // 6. 回出发点
        navigateTo(HOME, 1, 1);

        finishNavigation();
    }



    // 收尾：停车、复位标志，才能再次按 g
    void finishNavigation()
    {
        move_base_.cancelGoal();
        stopRobot();
        is_navigating_ = false;
        ROS_INFO("[02] ===== DONE, press g to run again =====");
    }

    ros::NodeHandle nh_;
    MoveBaseClient move_base_;
    ros::Publisher cmd_vel_pub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber trigger_sub_;

    std::vector<Waypoint> route_;
    std::atomic<bool> is_navigating_;
    double current_x_;
    double current_y_;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "nav_02");
    NavigationController controller;
    ROS_INFO("[02] Node started. Press g in voice terminal to run.");
    ros::spin();
    return 0;
}
