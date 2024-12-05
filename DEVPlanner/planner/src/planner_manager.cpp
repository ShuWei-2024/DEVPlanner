#include <planner/planner_manager.h>


namespace DEVPlanner
{
    plannerManager::plannerManager(const ros::NodeHandle& nh) : nh_(nh)
    {
		initParam();

        if (useFakeDetector_)
        {
			// initialize fake detector
			detector_.reset(new onboardDetector::fakeDetector (nh_));	
			map_.reset(new mapManager::dynamicMap (nh_, false));

			// free map callback
			freeMapTimer_ = nh_.createTimer(ros::Duration(0.01), &plannerManager::freeMapCB, this);
		}
    }

	void plannerManager::initParam()
	{
		if (not nh_.getParam("autonomous_flight/use_fake_detector", useFakeDetector_)){
			useFakeDetector_ = false;
			cout << "[AutoFlight]: No use fake detector param found. Use default: false." << endl;
		}
		else{
			cout << "[AutoFlight]: Use fake detector is set to: " << useFakeDetector_ << "." << endl;
		}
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
}
