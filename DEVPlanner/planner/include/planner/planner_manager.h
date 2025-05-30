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
#include <traj_utils/PolyTraj.h>
#include <std_msgs/Empty.h>
#include <random>
#include <ctime>
#include <thread>
#include <atomic>

namespace DEVPlanner
{
    class LocalPlanner
    {
    protected:
        Config& config_;
        TrajContainer& traj_;

    public:
        LocalPlanner(Config& conf, TrajContainer& traj);
        virtual ~LocalPlanner() = 0;
        
        typedef std::shared_ptr<LocalPlanner> Ptr;

        void reset();

        void setLocalTraj(const poly_traj::Trajectory &trajectory, const PtsChk_t &pts_to_chk, const double &world_time, const int drone_id = -1);

        virtual void getNextLocalTarget(const double planning_horizen,
                                        const Eigen::Vector3d &start_pt,
                                        const Eigen::Vector3d &global_end_pt,
                                        Eigen::Vector3d &local_target_pos,
                                        Eigen::Vector3d &local_target_vel,
                                        bool &touch_goal) = 0;
    };

    class GlobalPlanner
    {
    protected:
        LocalPlanner::Ptr local_planner_;
        Config& config_;
        TrajContainer& traj_;

    public:
        GlobalPlanner(Config& conf, TrajContainer& traj, const LocalPlanner::Ptr& local_planner);
        virtual ~GlobalPlanner() = 0;

        typedef std::shared_ptr<GlobalPlanner> Ptr;

        void setGlobalTraj(const poly_traj::Trajectory &trajectory, const double &world_time);

        virtual bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
                                    const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
                                    const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc) = 0;
    };

    class MinJerkGlobalPlanner : public GlobalPlanner
    {
    public:
        MinJerkGlobalPlanner(Config& conf, TrajContainer& traj, const LocalPlanner::Ptr& local_planner);
        ~MinJerkGlobalPlanner() override {};
        
        bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
                            const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
                            const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc) override;
    };

    class HorizenSearchLocalPlanner : public LocalPlanner
    {
    public:
        HorizenSearchLocalPlanner(Config& conf, TrajContainer& traj);
        ~HorizenSearchLocalPlanner() override {};
        
        void getNextLocalTarget(const double planning_horizen,
                                const Eigen::Vector3d &start_pt,
                                const Eigen::Vector3d &global_end_pt,
                                Eigen::Vector3d &local_target_pos,
                                Eigen::Vector3d &local_target_vel,
                                bool &touch_goal) override;
    };

    class PlannerManager
    {
    public:
        enum FSM_EXEC_STATE
        {
            INIT,
            WAIT_TARGET,
            GEN_NEW_TRAJ,
            REPLAN_TRAJ,
            EXEC_TRAJ,
            EMERGENCY_STOP
        };

        PlannerManager(ros::NodeHandle& nh);
        virtual ~PlannerManager();

        void initPubSub();

        void freeMapCB(const ros::TimerEvent&); // using fake detector
        void execFSMCB(const ros::TimerEvent&);
        void checkCollisionCB(const ros::TimerEvent&);
        void reqMapCB(const ros::TimerEvent&);
        void goalCB(const geometry_msgs::PoseStamped::ConstPtr& msg);
        void odomCB(const nav_msgs::Odometry::ConstPtr& odom);

        void dataCollection();

        void printFSMExecState();
        void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);

        bool planNextWaypoint(const Eigen::Vector3d next_wp);
        bool planFromCurrentPos(const int trial_times);
        bool planFromLocalTraj(const int trial_times=1);
        void planFromGivenPoints(Eigen::Vector3d& startp, Eigen::Vector3d& startv,
                                 Eigen::Vector3d& starta, Eigen::Vector3d& endp,
                                 Eigen::Vector3d& endv, bool target_goal=true);
        bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj);
        bool reboundReplan(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
                           const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt,
                           const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
                           const bool flag_randomPolyTraj, const bool touch_goal);
        bool computeInitState(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, 
                              const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt, 
                              const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
                              const bool flag_randomPolyTraj, const double &ts,
                              poly_traj::MinJerkOpt &initMJO);
        bool mondifyInCollisionFinalGoal();
        bool setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal);
        void fillpolyTrajMsg(traj_utils::PolyTraj &poly_msg);
        void emergencyStop(Eigen::Vector3d stop_pos);
        bool reqMap(int type=-1);

    private:
        std::shared_ptr<mapManager::dynamicMap> map_;
		std::shared_ptr<onboardDetector::fakeDetector> detector_;
        ego_planner::PlanningVisualization::Ptr visualization_;
        PolyTrajOptimizer::Ptr ploy_traj_opt_;
        LocalPlanner::Ptr local_planner_;
        GlobalPlanner::Ptr global_planner_;

        ros::NodeHandle nh_;
        ros::Subscriber odomSub_;
        ros::Subscriber goalSub_;
        ros::ServiceClient map_client_;

        ros::Publisher poly_traj_pub_;
        ros::Publisher heartbeat_pub_;

        ros::Timer freeMapTimer_;
        ros::Timer exec_timer_;
        ros::Timer safety_timer_;
        ros::Timer map_req_timer_;

        nav_msgs::Odometry odom_;
        geometry_msgs::PoseStamped goal_;
        Eigen::Vector3d curr_pos_;
        Eigen::Vector3d curr_vel_;

        Eigen::Vector3d start_pt_, start_vel_, start_acc_;
        Eigen::Vector3d final_goal_;                         // goal state
        Eigen::Vector3d local_target_pt_, local_target_vel_; // local target state
        
        FSM_EXEC_STATE exec_state_;
        bool have_target_, have_new_target_, touch_goal_;
        bool odom_received_ = false;
        bool target_received_ = false;
        bool flag_escape_emergency_ = true;

        int continous_failures_count_ = 0;

        Config config_;
        TrajContainer traj_;

        std::thread data_collection_worker_;
        std::atomic<bool> all_thread_stop_;

        bool genPointPairInRange(const Eigen::Vector3d& min_range,
                                 const Eigen::Vector3d& max_range,
                                 double min_dist,
                                 double max_dist,
                                 std::mt19937& gen,
                                 Eigen::Vector3d& point1,
                                 Eigen::Vector3d& point2,
                                 int max_tries = 1000);
    };
}

#endif // PLANNER_MANAGER_H
