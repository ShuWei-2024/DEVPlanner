#ifndef PLANNER_MANAGER_H
#define PLANNER_MANAGER_H

#include <stdlib.h>
#include <map_manager/dynamicMap.h>
#include <onboard_detector/fakeDetector.h>
#include <traj_utils/plan_container.hpp>
#include <traj_utils/planning_visualization.h>
#include <optimizer/poly_traj_opt.hpp>
#include <dev_common/config.h>
#include <Eigen/Dense>

namespace DEVPlanner
{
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
        bool planFromGlobalTraj(const int trial_times);
        bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj);
        void getLocalTarget(const double planning_horizen, const Eigen::Vector3d &start_pt,
                            const Eigen::Vector3d &global_end_pt,Eigen::Vector3d &local_target_pos,
                            Eigen::Vector3d &local_target_vel,bool &touch_goal);
        bool reboundReplan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
                           const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt,
                           const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
                           const bool flag_randomPolyTraj, const bool touch_goal);
        bool computeInitState(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, 
                              const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt, 
                              const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
                              const bool flag_randomPolyTraj, const double &ts,
                              poly_traj::MinJerkOpt &initMJO);
        bool setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal);

    private:
        std::shared_ptr<mapManager::dynamicMap> map_;
		std::shared_ptr<onboardDetector::fakeDetector> detector_;
        ego_planner::PlanningVisualization::Ptr visualization_;
        PolyTrajOptimizer::Ptr ploy_traj_opt_;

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

        Eigen::Vector3d start_pt_, start_vel_, start_acc_;
        Eigen::Vector3d final_goal_;                         // goal state
        Eigen::Vector3d local_target_pt_, local_target_vel_; // local target state
        bool have_target_, have_new_target_, touch_goal_;

        ego_planner::TrajContainer traj_;

        bool odomReceived_ = false;
        bool targetReceived_ = false;

        int continous_failures_count_ = 0;

        Config config_;

        FSM_EXEC_STATE exec_state_;
    };
}

#endif // PLANNER_MANAGER_H
