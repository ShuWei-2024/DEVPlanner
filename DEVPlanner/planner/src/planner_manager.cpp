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

		visualization_.reset(new ego_planner::PlanningVisualization(nh_));

		initSub();

		exec_state_ = FSM_EXEC_STATE::INIT;

    	exec_timer_ = nh.createTimer(ros::Duration(0.01), &plannerManager::execFSMCB, this);
   		safety_timer_ = nh.createTimer(ros::Duration(0.05), &plannerManager::checkCollisionCB, this);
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

	void plannerManager::execFSMCB(const ros::TimerEvent&)
	{
		exec_timer_.stop();

		static int fsm_num = 0;
		fsm_num++;
		if (fsm_num == 100)
		{
			printFSMExecState();
			if (!odomReceived_)
				cout << "no odom." << endl;
			if (!targetReceived_)
				cout << "wait for goal or trigger." << endl;
			fsm_num = 0;
		}

		switch (exec_state_)
		{
			case INIT:
			{
				if (!odomReceived_)
				{
					goto force_return;
				}
				changeFSMExecState(WAIT_TARGET, "FSM");
				break;
			}

			case WAIT_TARGET:
			{
				if (!targetReceived_)
					goto force_return;
				
				break;
			}

			case GEN_NEW_TRAJ:
			{
				// bool success = planFromGlobalTraj(10); // zx-todo
				// if (success)
				// {
				// 	changeFSMExecState(EXEC_TRAJ, "FSM");
				// }
				// else
				// {
				// 	changeFSMExecState(GEN_NEW_TRAJ, "FSM");
				// }
				break;
			}

			default:
				break;
		}

	force_return:;
    	exec_timer_.start();
	}

	void plannerManager::checkCollisionCB(const ros::TimerEvent&)
	{

	}

	void plannerManager::goalCB(const geometry_msgs::PoseStamped::ConstPtr& msg)
	{
		if (msg->pose.position.z < -0.1)
			return;

		goal_ = *msg;

		ROS_INFO("Received goal: %f, %f, %f", msg->pose.position.x, msg->pose.position.y, 1.0);

		Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, 1.0);
		if (planNextWaypoint(end_wp))
		{
			targetReceived_ = true;
		}
	}

	void plannerManager::odomCB(const nav_msgs::Odometry::ConstPtr &odom)
	{
		odom_ = *odom;
		
		currPos_(0) = odom_.pose.pose.position.x;
		currPos_(1) = odom_.pose.pose.position.y;
		currPos_(2) = odom_.pose.pose.position.z;

		currVel_(0) = odom_.twist.twist.linear.x;
    	currVel_(1) = odom_.twist.twist.linear.y;
    	currVel_(2) = odom_.twist.twist.linear.z;
		
		if (!odomReceived_)
		{
			odomReceived_ = true;
		}
	}

	void plannerManager::printFSMExecState()
	{
		static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

		cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
	}

	void plannerManager::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
	{
		static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
		int pre_s = int(exec_state_);
		
		exec_state_ = new_state;
		
		cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
	}

	bool plannerManager::planNextWaypoint(const Eigen::Vector3d next_wp)
	{
		bool success = false;

		std::vector<Eigen::Vector3d> one_pt_wps;
		one_pt_wps.push_back(next_wp);

		success = planGlobalTrajWaypoints(currPos_, currVel_, 
										  Eigen::Vector3d::Zero(),
										  one_pt_wps, Eigen::Vector3d::Zero(),
									      Eigen::Vector3d::Zero());

		// visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

		if (success)
		{
			// final_goal_ = next_wp;

			/*** display ***/
			constexpr double step_size_t = 0.1;
			int i_end = floor(traj_.global_traj.duration / step_size_t);
			vector<Eigen::Vector3d> gloabl_traj(i_end);
			for (int i = 0; i < i_end; i++)
			{
				gloabl_traj[i] = traj_.global_traj.traj.getPos(i * step_size_t);
			}
			
			// have_target_ = true;
			// have_new_target_ = true;

			/*** FSM ***/
			if (exec_state_ != WAIT_TARGET)
			{
				while (exec_state_ != EXEC_TRAJ)
				{
					ros::spinOnce();
					ros::Duration(0.001).sleep();
				}

				changeFSMExecState(REPLAN_TRAJ, "TRIG");
			}
			
			// visualization_->displayGoalPoint(final_goal_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
			visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
		}
		else
		{
			ROS_ERROR("Unable to generate global trajectory!");
		}

		return success;
	}

	bool plannerManager::planGlobalTrajWaypoints(
      const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
      const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
	{
		poly_traj::MinJerkOpt globalMJO;
		Eigen::Matrix<double, 3, 3> headState, tailState;
		headState << start_pos, start_vel, start_acc;
		tailState << waypoints.back(), end_vel, end_acc;
		Eigen::MatrixXd innerPts;

		// 获取内部点
		if (waypoints.size() > 1)
		{
			innerPts.resize(3, waypoints.size() - 1);
			for (int i = 0; i < (int)waypoints.size() - 1; ++i)
			{
				innerPts.col(i) = waypoints[i];
			}
		}

		globalMJO.reset(headState, tailState, waypoints.size());

		double des_vel = config_.max_vel / 1.5;
		Eigen::VectorXd time_vec(waypoints.size());

		for (int j = 0; j < 2; ++j)
		{
			// 分配每段时间
			for (size_t i = 0; i < waypoints.size(); ++i)
			{
				time_vec(i) = (i == 0) ? (waypoints[0] - start_pos).norm() / des_vel
									: (waypoints[i] - waypoints[i - 1]).norm() / des_vel;
			}
			
			// 拟合多项式轨迹
			globalMJO.generate(innerPts, time_vec);

			if (globalMJO.getTraj().getMaxVelRate() < config_.max_vel ||
				start_vel.norm() > config_.max_vel ||
				end_vel.norm() > config_.max_vel)
			{
				break;
			}

			// DEBUG
			if (j == 2)
			{
				ROS_WARN("Global traj MaxVel = %f > set_max_vel", globalMJO.getTraj().getMaxVelRate());
				cout << "headState=" << endl
					<< headState << endl;
				cout << "tailState=" << endl
					<< tailState << endl;
			}

			// 期望速度太大不满足速度限制
			des_vel /= 1.5;
		}

		auto time_now = ros::Time::now();
		traj_.setGlobalTraj(globalMJO.getTraj(), time_now.toSec());

		return true;
	}
}
