#ifndef PLANNER_MANAGER_H
#define PLANNER_MANAGER_H

#include <map_manager/dynamicMap.h>
#include <onboard_detector/fakeDetector.h>
#include <Eigen/Dense>

namespace DEVPlanner
{
    struct Config
    {
        bool useFakeDetector;
        std::string targetTopic;
        std::string odomTopic;

        Config(const ros::NodeHandle& nh)
        {
            getParam(nh, "planner_manager/use_fake_detector", useFakeDetector, true);
            getParam(nh, "planner_manager/target_topic", targetTopic, std::string("/move_base_simple/goal"));
            getParam(nh, "planner_manager/odom_topic", odomTopic, std::string("/mavros/local_position/odom"));
        }

        template<typename T>
        inline void getParam(const ros::NodeHandle& nh, const std::string& param,  T& dest, const T& _default)
        {
            if (not nh.getParam(param, dest))
            {
			    dest = _default;
			    cout << "[plannerManager]: No " << param << " param found. Use default: " << _default << endl;
            }
            else
            {
                cout << "[plannerManager]: " << param << " is set to: " << dest << endl;
            }
        }
    };

    class plannerManager
    {
    public:
        plannerManager(const ros::NodeHandle& nh);

        void initSub();

        void freeMapCB(const ros::TimerEvent&); // using fake detector
        void goalCB(const geometry_msgs::PoseStamped::ConstPtr &msg);
        void odomCB(const nav_msgs::Odometry::ConstPtr& odom);
	
    private:
        std::shared_ptr<mapManager::dynamicMap> map_;
		std::shared_ptr<onboardDetector::fakeDetector> detector_;

        ros::NodeHandle nh_;
        ros::Subscriber odomSub_;
        ros::Subscriber goalSub_;

        ros::Timer freeMapTimer_;

        nav_msgs::Odometry odom_;
        geometry_msgs::PoseStamped goal_;
        Eigen::Vector3d currPos_;

        bool odomReceived_ = false;

        Config config_;
    };
}

#endif // PLANNER_MANAGER_H
