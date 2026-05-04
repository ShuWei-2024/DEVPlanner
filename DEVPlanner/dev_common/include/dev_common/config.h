#ifndef DEV_COMMON_H
#define DEV_COMMON_H

#include <string>
#include <ros/ros.h>
#include <iostream>

namespace DEVPlanner
{
    struct Config
    {
        enum PlannerMode
        {
            MODE_PLANNER,
            MODE_DATA_COLLECTION,
            MODE_TEST_PLANNER
        };

        // planner_manager
        bool use_fake_detector;
        std::string target_topic;
        std::string odom_topic;
        std::string poly_traj_topic;
        std::string traj_points_topic;
        double min_thrust;
        double max_thrust;
        double max_vel;
        double max_acc;
        double max_omg;
        double max_tilt_angle;
        double planning_horizen;
        double polyTraj_piece_length;
        double emergency_thresh_time;
        double vehicle_mass;
        double grav_acc;
        double horiz_drag;
        double vert_drag;
        double paras_drag;
        double replan_thresh;
        int    planner_mode;
        double collect_points_interval;
        bool use_diffusion_init;
        std::string diffusion_config_path;
        double diffusion_point_dt;
        double diffusion_init_sample_dt;
        double diffusion_min_sample_dist;
        double diffusion_max_turn_angle;
        double diffusion_obs_clearance;
        double diffusion_obs_weight;
        double diffusion_goal_tolerance;
        int diffusion_min_piece_num;
        
        // optimization
        int constraint_points_perPiece;
        double wei_obs;
        double wei_time;
        double obs_clearance;
        double weight_pos;
        double weight_vel;
        double weight_omg;
        double weight_theta;
        double weight_thrust;
        double speed_eps;

        Config(const ros::NodeHandle& nh)
        {
            getParam(nh, "/planner_manager/use_fake_detector", use_fake_detector, true);
            getParam(nh, "/planner_manager/target_topic", target_topic, std::string("/move_base_simple/goal"));
            getParam(nh, "/planner_manager/odom_topic", odom_topic, std::string("/mavros/local_position/odom"));
            getParam(nh, "/planner_manager/poly_traj_topic", poly_traj_topic, std::string("/ploy_traj_cmd"));
            getParam(nh, "/planner_manager/traj_points_topic", traj_points_topic, std::string("/traj_points"));
            getParam(nh, "/planner_manager/min_thrust", min_thrust, 2.0);
            getParam(nh, "/planner_manager/max_thrust", max_thrust, 12.0);
            getParam(nh, "/planner_manager/max_vel", max_vel, 1.5);
            getParam(nh, "/planner_manager/max_acc", max_acc, 3.0);
            getParam(nh, "/planner_manager/max_omg", max_omg, 2.1);
            getParam(nh, "/planner_manager/max_tilt_angle", max_tilt_angle, 1.05);
            getParam(nh, "/planner_manager/planning_horizen", planning_horizen, 5.0);
            getParam(nh, "/planner_manager/polyTraj_piece_length", polyTraj_piece_length, 1.5);
            getParam(nh, "/planner_manager/emergency_thresh_time", emergency_thresh_time, 1.0);
            getParam(nh, "/planner_manager/vehicle_mass", vehicle_mass, 0.61);
            getParam(nh, "/planner_manager/grav_acc", grav_acc, 9.8);
            getParam(nh, "/planner_manager/horiz_drag", horiz_drag, 0.70);
            getParam(nh, "/planner_manager/vert_drag", vert_drag, 0.80);
            getParam(nh, "/planner_manager/paras_drag", paras_drag, 0.01);
            getParam(nh, "/planner_manager/speed_eps", speed_eps, 0.0001);
            getParam(nh, "/planner_manager/replan_thresh", replan_thresh, 1.0);
            getParam(nh, "/planner_manager/planner_mode", planner_mode, static_cast<int>(MODE_PLANNER));
            getParam(nh, "/planner_manager/collect_points_interval", collect_points_interval, 0.1);
            getParam(nh, "/planner_manager/use_diffusion_init", use_diffusion_init, false);
            getParam(nh, "/planner_manager/diffusion_config_path", diffusion_config_path, std::string(""));
            getParam(nh, "/planner_manager/diffusion_point_dt", diffusion_point_dt, 0.1);
            getParam(nh, "/planner_manager/diffusion_init_sample_dt", diffusion_init_sample_dt, 0.2);
            getParam(nh, "/planner_manager/diffusion_min_sample_dist", diffusion_min_sample_dist, 0.05);
            getParam(nh, "/planner_manager/diffusion_max_turn_angle", diffusion_max_turn_angle, 2.1);
            getParam(nh, "/planner_manager/diffusion_obs_clearance", diffusion_obs_clearance, 0.4);
            getParam(nh, "/planner_manager/diffusion_obs_weight", diffusion_obs_weight, 1.0);
            getParam(nh, "/planner_manager/diffusion_goal_tolerance", diffusion_goal_tolerance, 0.5);
            getParam(nh, "/planner_manager/diffusion_min_piece_num", diffusion_min_piece_num, 2);

            getParam(nh, "/optimization/constraint_points_perPiece", constraint_points_perPiece, 5);
            getParam(nh, "/optimization/weight_obstacle", wei_obs, 10000.0);
            getParam(nh, "/optimization/weight_time", wei_time, 10.0);
            getParam(nh, "/optimization/obstacle_clearance", obs_clearance, 0.1);
            getParam(nh, "/optimization/weight_pos", weight_pos, 1.0e+4);
            getParam(nh, "/optimization/weight_vel", weight_vel, 1.0e+4);
            getParam(nh, "/optimization/weight_omg", weight_omg, 1.0e+4);
            getParam(nh, "/optimization/weight_theta", weight_theta, 1.0e+4);
            getParam(nh, "/optimization/weight_thrust", weight_thrust, 1.0e+5);
        }

        template<typename T>
        inline void getParam(const ros::NodeHandle& nh, const std::string& param,  T& dest, const T& _default)
        {
            if (not nh.getParam(param, dest))
            {
			    dest = _default;
			    std::cout << "\033[0;33m" << "[Config]: No " << param << " param found. Use default: " << _default << "\033[0m" << std::endl;
            }
            else
            {
                std::cout << "[Config]: " << param << " is set to: " << dest << std::endl;
            }
        }
    };
} // DEVPlanner

#endif // DEV_COMMON_H
