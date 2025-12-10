#ifndef PROJECT_DISPLAT_MSGS_H
#define PROJECT_DISPLAT_MSGS_H

#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <Eigen/Sparse>
#include <traj_utils/PolyTraj.h>
#include <optimizer/poly_traj_utils.hpp>

namespace ft
{
    class DisplayMsgs
    {
    private:
        int horizon;
        geometry_msgs::Point pt, nm;
    public:
        boost::shared_ptr<poly_traj::Trajectory> traj_;
        nav_msgs::Path trajPred_msg;
        visualization_msgs::Marker theta_msg;

        DisplayMsgs(int horizon_);
        void setTrajectory(boost::shared_ptr<poly_traj::Trajectory>& traj);
        void displayTheta(Eigen::SparseMatrix<double>& state);
        void displayPredict(Eigen::SparseMatrix<double>& statePredict);
    };

}//namespace ft

#endif