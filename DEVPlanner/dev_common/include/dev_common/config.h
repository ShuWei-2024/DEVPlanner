#ifndef DEV_COMMON_H
#define DEV_COMMON_H

#include <string>
#include <ros/ros.h>
#include <iostream>

namespace DEVPlanner
{
    struct Config
    {
        // planner_manager
        bool useFakeDetector;
        std::string targetTopic;
        std::string odomTopic;
        double max_vel;
        double max_acc;
        double planning_horizen;
        double polyTraj_piece_length;
        
        // optimization
        int constraint_points_perPiece;
        double wei_obs;
        double wei_obs_soft;
        double wei_sqrvar;
        double wei_time;
        double obs_clearance;
        double obs_clearance_soft;

        Config(const ros::NodeHandle& nh)
        {
            getParam(nh, "planner_manager/use_fake_detector", useFakeDetector, true);
            getParam(nh, "planner_manager/target_topic", targetTopic, std::string("/move_base_simple/goal"));
            getParam(nh, "planner_manager/odom_topic", odomTopic, std::string("/mavros/local_position/odom"));
            getParam(nh, "planner_manager/max_vel", max_vel, 1.5);
            getParam(nh, "planner_manager/max_acc", max_acc, 3.0);
            getParam(nh, "planner_manager/planning_horizen", planning_horizen, 5.0);
            getParam(nh, "planner_manager/polyTraj_piece_length", polyTraj_piece_length, 1.5);

            getParam(nh, "optimization/constraint_points_perPiece", constraint_points_perPiece, 5);
            getParam(nh, "optimization/weight_obstacle", wei_obs, 10000.0);
            getParam(nh, "optimization/weight_obstacle_soft", wei_obs_soft, 5000.0);
            getParam(nh, "optimization/weight_sqrvariance", wei_sqrvar, 10000.0);
            getParam(nh, "optimization/weight_time", wei_time, 10.0);
            getParam(nh, "optimization/obstacle_clearance", obs_clearance, 0.1);
            getParam(nh, "optimization/obstacle_clearance_soft", obs_clearance_soft, 0.5);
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