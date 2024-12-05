#ifndef DEV_PLANNER_NODE
#define DEV_PLANNER_NODE

#include <map_manager/dynamicMap.h>
#include <onboard_detector/fakeDetector.h>

namespace DEVPlanner
{
    class plannerManager
    {
    public:
        plannerManager(const ros::NodeHandle& nh);

        void initParam();

        void freeMapCB(const ros::TimerEvent&); // using fake detector
    private:
        std::shared_ptr<mapManager::dynamicMap> map_;
		std::shared_ptr<onboardDetector::fakeDetector> detector_;

        ros::NodeHandle nh_;

        ros::Timer freeMapTimer_;

        // parameters
        bool useFakeDetector_;
    };
}

#endif // DEV_PLANNER_NODE
