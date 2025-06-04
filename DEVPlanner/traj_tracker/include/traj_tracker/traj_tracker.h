#ifndef TRAJ_TRACKER_H
#define TRAJ_TRACKER_H

#include <ros/ros.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <nav_msgs/Odometry.h>
#include <traj_utils/PolyTraj.h>
#include <optimizer/poly_traj_utils.hpp>
#include <std_msgs/Empty.h>
#include <visualization_msgs/Marker.h>
#include <string>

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
        void cmd_callback(const ros::TimerEvent &e);

        std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d &pos, double dt);
        void publish_cmd(const Eigen::Vector3d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a, const Eigen::Vector3d& j, double y, double yd);

        template<typename T>
        inline void getParam(const std::string& param,  T& dest, const T& _default)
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

        ros::Publisher pos_cmd_pub_;
        ros::Subscriber poly_traj_sub_;
        ros::Subscriber heartbeat_sub_;
        ros::Timer cmd_timer_;

        quadrotor_msgs::PositionCommand cmd_;
        
        bool receive_traj_ = false;
        boost::shared_ptr<poly_traj::Trajectory> traj_;
        double traj_duration_;
        int traj_id_;
        
        ros::Time start_time_;
        ros::Time heartbeat_time_;
        
        Eigen::Vector3d last_pos_;

        // yaw control
        double last_yaw_, last_yawdot_, slowly_flip_yaw_target_, slowly_turn_to_center_target_;
        
        // parameters
        double time_forward_;
        bool flip_yaw_at_end_, turn_yaw_to_center_at_end_;
        double yaw_dot_max_per_sec_;
        double yaw_dot_dot_max_per_sec_;
        std::string position_cmd_topic_;

        ros::NodeHandle nh_;
    };
}

#endif // TRAJ_TRACKER_H