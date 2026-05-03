#ifndef TRAJ_TRACKER_H
#define TRAJ_TRACKER_H

#include <ros/ros.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <nav_msgs/Odometry.h>
#include <traj_utils/PolyTraj.h>
#include <traj_tracker/posCtrlDebug.h>
#include <optimizer/poly_traj_utils.hpp>
#include <std_msgs/Empty.h>
#include <std_msgs/Float64.h>
#include <visualization_msgs/Marker.h>
#include <string>
#include <traj_tracker/mpc_solver.h>
#include <mutex>


template <class T>
std::ostream& operator<<(std::ostream& os, const std::vector<T>& v)
{
    os << "[";
    for (size_t i = 0; i < v.size(); ++i)
    {
        if (i) os << ", ";
        os << v[i];
    }
    os << "]";
    
    return os;
}

namespace DEVPlanner
{
    class TrajTracker
    {
    public:
        TrajTracker(ros::NodeHandle nh);
        ~TrajTracker() {};

    private:
        void heartbeat_callback(std_msgs::EmptyPtr msg);
        void poly_traj_callback(traj_utils::PolyTrajPtr msg);
        void cmd_callback(const ros::TimerEvent& e);
        void odom_callback(const nav_msgs::Odometry& odom);
        void mpc_callback(const ros::TimerEvent& event);
        void debug_callback(const ros::TimerEvent& event);

        std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d& pos, double dt);
        void publish_cmd(const Eigen::Vector3d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a, const Eigen::Vector3d& j, double y, double yd);

        template<typename T>
        inline void getParam(const std::string& param, T& dest, const T& _default)
        {
            if (not nh_.getParam(param, dest))
            {
                dest = _default;
                std::cout << "\033[0;33m" << "[TrajTracker.Config]: No " << param << " param found. Use default: " << _default << "\033[0m" << std::endl;
            }
            else
            {
                std::cout << "[TrajTracker.Config]: " << param << " is set to: " << dest << std::endl;
            }
        }

        boost::shared_ptr<ft::MpcSolver> mpc_solver;
        nav_msgs::Odometry global_odom;
        Eigen::Vector3d pDrone, vDrone, aDrone;
        bool state_predict_done = false;
        int fail_times = 0;
        double real_time = 0;
        double mpcT = 0.05;
        double odomT;
        ros::Time tStart, tFinal, tOdom, tMpc;
        bool emergency_stop = false;
        bool finished = false;

        Eigen::SparseMatrix<double> stateOdom;
        Eigen::SparseMatrix<double> stateOdomPrevious;
        Eigen::SparseMatrix<double> stateCmd;
        Eigen::SparseMatrix<double> stateMpc;

        Eigen::SparseMatrix<double> stateL;
        Eigen::SparseMatrix<double> stateR;

        ros::Publisher pos_cmd_pub_;
        ros::Subscriber poly_traj_sub_;
        ros::Subscriber heartbeat_sub_;
        ros::Subscriber sub_odom_;
        ros::Timer cmd_timer_;
        ros::Timer timer_mpc_;

        ros::Publisher theta_pub_;
        ros::Publisher predict_pub_;
        ros::Publisher debug_pub_;

        quadrotor_msgs::PositionCommand cmd_;

        bool enable_mpc = true;
        bool enable_debug = false;
        bool receive_traj_ = false;
        boost::shared_ptr<poly_traj::Trajectory> traj_;
        double traj_duration_ = 0;
        int traj_id_;

        ros::Time start_time_;
        ros::Time heartbeat_time_;

        Eigen::Vector3d last_pos_;
        // yaw control
        double last_yaw_, last_yawdot_, slowly_flip_yaw_target_, slowly_turn_to_center_target_;

        std::mutex mpc_mutex;

        // parameters
        double time_forward_;
        bool flip_yaw_at_end_, turn_yaw_to_center_at_end_;
        double yaw_dot_max_per_sec_;
        double yaw_dot_dot_max_per_sec_;
        std::string position_cmd_topic_;

        int horizon;
        double qVTheta;
        double dTheta;
        std::vector<double> stateUpper;
        std::vector<double> stateLower;
        std::vector<double> inputUpper;
        std::vector<double> inputLower;

        ros::NodeHandle nh_;
    };
}

#endif // TRAJ_TRACKER_H
