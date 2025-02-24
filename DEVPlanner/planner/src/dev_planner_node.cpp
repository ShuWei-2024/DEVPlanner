#include <ros/ros.h>
#include <planner/planner_manager.h>


int main(int argc, char* argv[])
{
    ros::init(argc, argv, "dynamic_environment_planner_node");
    ros::NodeHandle nh;

    DEVPlanner::PlannerManager g_planner(nh);

    ros::spin();

    return 0;
}