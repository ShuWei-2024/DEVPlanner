#include <traj_tracker/traj_tracker.h>


int main(int argc, char **argv)
{
    ros::init(argc, argv, "traj_tracker_node");

    ros::NodeHandle nh("~");
    DEVPlanner::TrajTracker traj_tracker(nh);

    ros::spin();

    return 0;
}