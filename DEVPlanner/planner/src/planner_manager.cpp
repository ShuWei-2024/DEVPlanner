#include <planner/planner_manager.h>


namespace DEVPlanner
{
    plannerManager::plannerManager(const ros::NodeHandle& nh) 
	: nh_(nh),
	 config_(nh)
    {
        if (config_.useFakeDetector)
        {
			// initialize fake detector
			detector_.reset(new onboardDetector::fakeDetector (nh_));	
			map_.reset(new mapManager::dynamicMap (nh_, false));

			// free map callback
			freeMapTimer_ = nh_.createTimer(ros::Duration(0.01), &plannerManager::freeMapCB, this);
		}

		initSub();
    }

	void plannerManager::initSub()
	{
		odomSub_ = nh_.subscribe<nav_msgs::Odometry>(config_.odomTopic, 100, &plannerManager::odomCB, this,
													 ros::TransportHints().tcpNoDelay());
		goalSub_ = nh_.subscribe(config_.targetTopic, 1, &plannerManager::goalCB, this,
								 ros::TransportHints().tcpNoDelay());
	}

    void plannerManager::freeMapCB(const ros::TimerEvent&)
    {
		std::vector<onboardDetector::box3D> obstacles;
		std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> freeRegions;
		
        detector_->getObstacles(obstacles);
		double fov = 1.57;
		
        for (onboardDetector::box3D ob: obstacles)
        {
			if (detector_->isObstacleInSensorRange(ob, fov))
            {
				Eigen::Vector3d lowerBound (ob.x-ob.x_width/2-0.3, ob.y-ob.y_width/2-0.3, ob.z);
				Eigen::Vector3d upperBound (ob.x+ob.x_width/2+0.3, ob.y+ob.y_width/2+0.3, ob.z+ob.z_width+0.3);
				
                freeRegions.push_back(std::make_pair(lowerBound, upperBound));
			}
		}
		
        map_->updateFreeRegions(freeRegions);
		map_->freeRegions(freeRegions);
	}

	void plannerManager::goalCB(const geometry_msgs::PoseStamped::ConstPtr &msg)
	{
		goal_ = *msg;
	}

	void plannerManager::odomCB(const nav_msgs::Odometry::ConstPtr& odom)
	{
		odom_ = *odom;
		
		currPos_(0) = odom_.pose.pose.position.x;
		currPos_(1) = odom_.pose.pose.position.y;
		currPos_(2) = odom_.pose.pose.position.z;
		
		if (!odomReceived_)
		{
			odomReceived_ = true;
		}
	}
}
