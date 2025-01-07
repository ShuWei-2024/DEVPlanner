#ifndef PLANNER_MANAGER_H
#define PLANNER_MANAGER_H

#include <map_manager/dynamicMap.h>
#include <onboard_detector/fakeDetector.h>
#include <traj_utils/plan_container.hpp>
#include <traj_utils/planning_visualization.h>
#include <Eigen/Dense>
#include <string>

namespace DEVPlanner
{
    struct Config
    {
        bool useFakeDetector;
        std::string targetTopic;
        std::string odomTopic;
        double max_vel;

        Config(const ros::NodeHandle& nh)
        {
            getParam(nh, "planner_manager/use_fake_detector", useFakeDetector, true);
            getParam(nh, "planner_manager/target_topic", targetTopic, std::string("/move_base_simple/goal"));
            getParam(nh, "planner_manager/odom_topic", odomTopic, std::string("/mavros/local_position/odom"));
            getParam(nh, "planner_manager/max_vel", max_vel, 1.5);
        }

        template<typename T>
        inline void getParam(const ros::NodeHandle& nh, const std::string& param,  T& dest, const T& _default)
        {
            if (not nh.getParam(param, dest))
            {
			    dest = _default;
			    cout << "[plannerManager]: No " << param << " param found. Use default: " << _default << endl;
            }
            else
            {
                cout << "[plannerManager]: " << param << " is set to: " << dest << endl;
            }
        }
    };

    class plannerManager
    {
    public:
        enum FSM_EXEC_STATE
        {
            INIT,
            WAIT_TARGET,
            GEN_NEW_TRAJ,
            REPLAN_TRAJ,
            EXEC_TRAJ,
            EMERGENCY_STOP,
            SEQUENTIAL_START
        };

        plannerManager(const ros::NodeHandle& nh);

        void initSub();

        void freeMapCB(const ros::TimerEvent&); // using fake detector
        void execFSMCB(const ros::TimerEvent&);
        void checkCollisionCB(const ros::TimerEvent&);

        void goalCB(const geometry_msgs::PoseStamped::ConstPtr& msg);
        void odomCB(const nav_msgs::Odometry::ConstPtr& odom);

        void printFSMExecState();
        void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);

        bool planNextWaypoint(const Eigen::Vector3d next_wp);
        bool planGlobalTrajWaypoints(
            const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
            const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
            const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);

	
    private:
        std::shared_ptr<mapManager::dynamicMap> map_;
		std::shared_ptr<onboardDetector::fakeDetector> detector_;
        ego_planner::PlanningVisualization::Ptr visualization_;

        ros::NodeHandle nh_;
        ros::Subscriber odomSub_;
        ros::Subscriber goalSub_;

        ros::Timer freeMapTimer_;
        ros::Timer exec_timer_;
        ros::Timer safety_timer_;

        nav_msgs::Odometry odom_;
        geometry_msgs::PoseStamped goal_;
        Eigen::Vector3d currPos_;
        Eigen::Vector3d currVel_;

        ego_planner::TrajContainer traj_;

        bool odomReceived_ = false;
        bool targetReceived_ = false;

        Config config_;

        FSM_EXEC_STATE exec_state_;
    };
}

#endif // PLANNER_MANAGER_H
