#include <traj_tracker/display_msgs.h>
#include <traj_tracker/model.h>
#include <Eigen/Dense>
#include <ros/ros.h>

using namespace std;
namespace ft
{
    DisplayMsgs::DisplayMsgs(int horizon_): horizon(horizon_)
    {
        // initialize msgs:
        trajPred_msg.header.frame_id = "map";
        // pre malloc for trajPred_msg
        trajPred_msg.poses.resize(horizon);

        theta_msg.header.frame_id = "map";
        theta_msg.type = visualization_msgs::Marker::ARROW;
        theta_msg.action = visualization_msgs::Marker::ADD;
        theta_msg.scale.x = 0.06;
        theta_msg.scale.y = 0.1;
        theta_msg.scale.z = 0;
        theta_msg.color.a = 1;
        theta_msg.color.r = 0;
        theta_msg.color.g = 0;
        theta_msg.color.b = 1;
        theta_msg.pose.orientation.w = 1;
    }

    void DisplayMsgs::setTrajectory(boost::shared_ptr<poly_traj::Trajectory>& traj)
    {
        traj_ = traj;
    }

    void DisplayMsgs::displayTheta(Eigen::SparseMatrix<double>& state)
    {
        double theta = state.coeffRef(Model::numState - Model::numOrder, 0);
        theta_msg.points.clear();
        Eigen::Vector3d pos, vel;
        traj_->getPV(theta, pos, vel);
        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        theta_msg.points.push_back(pt);
        pt.x += vel(0);
        pt.y += vel(1);
        pt.z += vel(2);
        theta_msg.points.push_back(pt);
    }

    void DisplayMsgs::displayPredict(Eigen::SparseMatrix<double>& statePredict)
    {
        geometry_msgs::PoseStamped tmpPose;
        for (unsigned int i = 0; i < horizon; ++i)
        {
            tmpPose.pose.position.x = statePredict.coeffRef(0, i);
            tmpPose.pose.position.y = statePredict.coeffRef(Model::numOrder, i);
            tmpPose.pose.position.z = statePredict.coeffRef(2 * Model::numOrder, i);
            trajPred_msg.poses[i] = tmpPose;
        }
    }
}
