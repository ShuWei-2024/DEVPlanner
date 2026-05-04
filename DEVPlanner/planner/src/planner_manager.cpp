#include <planner/planner_manager.h>
#include <mockamap/reqMap.h>
#include <ros/package.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace DEVPlanner
{
    PlannerManager::PlannerManager(ros::NodeHandle& nh) 
	: nh_(nh),
	 config_(nh),
	 all_thread_stop_(false)
    {
        if (config_.use_fake_detector)
        {
			// initialize fake detector
			detector_.reset(new onboardDetector::fakeDetector (nh_));	
			map_.reset(new mapManager::dynamicESDFMap (nh_, false));

			// free map callback
			freeMapTimer_ = nh_.createTimer(ros::Duration(0.01), &PlannerManager::freeMapCB, this);
		}
		else
		{
			this->map_.reset(new mapManager::dynamicESDFMap (this->nh_));
		}

		visualization_.reset(new ego_planner::PlanningVisualization(nh_));

		ploy_traj_opt_.reset(new PolyTrajOptimizer(config_));
    	ploy_traj_opt_->setEnvironment(map_);

		local_planner_.reset(new HorizenSearchLocalPlanner(config_, traj_));
		global_planner_.reset(new MinJerkGlobalPlanner(config_, traj_, local_planner_));

		if (config_.use_diffusion_init && !initDiffusionPlanner())
		{
			ROS_ERROR("[PlannerManager] Failed to initialize diffusion planner. Fall back to original planner.");
			config_.use_diffusion_init = false;
		}

		initPubSub();
		heartbeat_worker_ = std::thread(&PlannerManager::heartbeatWorker, this);

		exec_state_ = FSM_EXEC_STATE::INIT;
		flag_escape_emergency_ = true;

		if(config_.planner_mode == Config::PlannerMode::MODE_PLANNER)
		{
			exec_timer_ = nh.createTimer(ros::Duration(0.01), &PlannerManager::execFSMCB, this);
   			safety_timer_ = nh.createTimer(ros::Duration(0.05), &PlannerManager::checkCollisionCB, this);
		}

		if(config_.planner_mode == Config::PlannerMode::MODE_TEST_PLANNER)
		{
			map_client_ = nh.serviceClient<mockamap::reqMap>("reqMap");
			map_req_timer_ = nh.createTimer(ros::Duration(60), &PlannerManager::reqMapCB, this);
		}

		if(config_.planner_mode == Config::PlannerMode::MODE_DATA_COLLECTION)
		{
			map_client_ = nh.serviceClient<mockamap::reqMap>("reqMap");
			map_req_timer_ = nh.createTimer(ros::Duration(0.02), &PlannerManager::reqMapCB, this);
			data_collection_worker_ = std::thread(&PlannerManager::dataCollection, this);
		}
	}

	PlannerManager::~PlannerManager()
	{
		all_thread_stop_.store(true);

		if(heartbeat_worker_.joinable())
			heartbeat_worker_.join();
		
		if(config_.planner_mode == Config::PlannerMode::MODE_DATA_COLLECTION)
			data_collection_worker_.join();

		freeMapTimer_.stop();
        exec_timer_.stop();
        safety_timer_.stop();
        map_req_timer_.stop();

		ros::Duration s(0.1);
		s.sleep();
	}

	void PlannerManager::initPubSub()
	{
		odomSub_ = nh_.subscribe<nav_msgs::Odometry>(config_.odom_topic, 100, &PlannerManager::odomCB, this,
													 ros::TransportHints().tcpNoDelay());
		goalSub_ = nh_.subscribe(config_.target_topic, 1, &PlannerManager::goalCB, this,
								 ros::TransportHints().tcpNoDelay());

		poly_traj_pub_ = nh_.advertise<traj_utils::PolyTraj>(config_.poly_traj_topic, 10);
    	heartbeat_pub_ = nh_.advertise<std_msgs::Empty>("/heartbeat", 10);
		traj_points_pub_ = nh_.advertise<traj_utils::TrajPoints>(config_.traj_points_topic, 100);
	}

	void PlannerManager::heartbeatWorker()
	{
		ros::Rate rate(20.0);
		while (ros::ok() && !all_thread_stop_.load())
		{
			std_msgs::Empty heartbeat_msg;
			heartbeat_pub_.publish(heartbeat_msg);
			rate.sleep();
		}
	}

	bool PlannerManager::initDiffusionPlanner()
	{
		if (config_.diffusion_config_path.empty())
		{
			ROS_ERROR("[PlannerManager] diffusion_config_path is empty.");
			return false;
		}

		try
		{
			std::string config_path = config_.diffusion_config_path;
			if (!config_path.empty() && config_path.front() != '/')
			{
				const std::string planner_pkg_path = ros::package::getPath("planner");
				if (planner_pkg_path.empty())
				{
					ROS_ERROR("[PlannerManager] Failed to resolve planner package path for diffusion config.");
					return false;
				}
				config_path = planner_pkg_path + "/" + config_path;
			}

			diffusion_planner_.reset(new devdiffusion::trt::TrajectoryPlanner(
				devdiffusion::trt::TrajectoryPlanner::CreateFromConfigFile(config_path)));
			diffusion_planner_->Initialize();

			const int cond_dim = diffusion_planner_->config().model.cond_dim;
			if (cond_dim == 3)
			{
				diffusion_history_len_ = 0;
			}
			else if (cond_dim > 0 && cond_dim % 6 == 0)
			{
				diffusion_history_len_ = cond_dim / 6;
			}
			else
			{
				ROS_ERROR("[PlannerManager] Unsupported diffusion cond_dim: %d", cond_dim);
				return false;
			}

			ROS_INFO("[PlannerManager] Diffusion planner initialized. config=%s history_len=%d",
			         config_path.c_str(), diffusion_history_len_);
			return true;
		}
		catch (const std::exception& e)
		{
			ROS_ERROR("[PlannerManager] Diffusion planner init exception: %s", e.what());
			return false;
		}
	}

    void PlannerManager::freeMapCB(const ros::TimerEvent&)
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

	bool PlannerManager::reqMap(int type)
	{
		bool ret = false;

		mockamap::reqMap req;
		req.request.type = type;

		if(map_client_.call(req))
		{
			this->map_.reset();
			ploy_traj_opt_->delete_map();

			this->map_.reset(new mapManager::dynamicESDFMap (this->nh_));
			ploy_traj_opt_->setEnvironment(map_);

			ret = true;
			
			cout << "[PlannerManager] Load new map" << endl;
		}

		return ret;
	}

	void PlannerManager::reqMapCB(const ros::TimerEvent&)
	{
		if(config_.planner_mode == Config::PlannerMode::MODE_DATA_COLLECTION)
		{
			if(!map_reload_pending_.load())
				return;

			int type = map_reload_type_.load();
			bool success = reqMap(type);
			map_reload_success_.store(success);
			map_reload_done_.store(true);
			map_reload_pending_.store(false);
			return;
		}

		reqMap();
	}

	bool PlannerManager::requestMapReloadBlocking(int type)
	{
		map_reload_type_.store(type);
		map_reload_success_.store(false);
		map_reload_done_.store(false);
		map_reload_pending_.store(true);

		ros::Rate wait_rate(200);
		while(ros::ok() && !all_thread_stop_.load() && !map_reload_done_.load())
		{
			wait_rate.sleep();
		}

		return map_reload_done_.load() && map_reload_success_.load();
	}

	bool PlannerManager::planFromGivenPoints(Eigen::Vector3d& startp, Eigen::Vector3d& startv,
											 Eigen::Vector3d& starta, Eigen::Vector3d& endp,
											 Eigen::Vector3d& endv, bool target_goal)
	{
		
		bool plan_success = reboundReplan(startp, startv, starta,
										  endp, endv,
										  true, false, target_goal);

		if (!plan_success)
		{
			plan_success = reboundReplan(startp, startv, starta,
										  endp, endv,
										  true, true, target_goal);
			if (!plan_success)
			{
				for (int i = 0; i < 20; i++)
				{
					plan_success = reboundReplan(startp, startv, starta,
												 endp, endv,
												 true, true, target_goal);
					if (plan_success)
						break;
				}
			}
		}

		return plan_success;
	}

	void PlannerManager::dataCollection()
	{
		Eigen::Vector3d min_range;
    	Eigen::Vector3d max_range;
		Eigen::Vector3d start;
		Eigen::Vector3d target;
		Eigen::Vector3d zero(0, 0, 0);

		int count_pair_points_per_map = 50;
		int count_pair_points = 0;

		map_client_.waitForExistence();

		ros::Duration s_map(1);
		while(!requestMapReloadBlocking())
		{
			ROS_WARN("request random map failed!!!");
			s_map.sleep();
		}

		map_->getMapRange(min_range, max_range);
		Eigen::Vector3d margin(1, 1, 0.5);
		min_range += margin;
		max_range -= margin;

		double max_dist = (max_range - min_range).norm();

		unsigned int seed = static_cast<unsigned int>(std::time(0));
		std::mt19937 gen(seed);

		cout << "min_range:" << min_range << " max_range:" << max_range << endl;
		cout << "max_dist:" << max_dist << " max_dist*1/6:" << max_dist*1/6 << " max_dist*5/6:" << max_dist*5/6 << endl;

		while (ros::ok() && !all_thread_stop_.load())
		{
			if(count_pair_points >= count_pair_points_per_map)
			{
				count_pair_points = 0;
				while(!requestMapReloadBlocking())
				{
					ROS_WARN("request random map failed!!!");
					s_map.sleep();
				}
			}

			count_pair_points++;

			if(!genPointPairInRange(min_range, max_range, max_dist*1/6, max_dist*5/6, gen, start, target))
			{
				continue;
			}

			// cout << "start:" << start.transpose() << " target:" << target.transpose() << endl;
			if(planFromGivenPoints(start, zero, zero, target, zero))
			{
				traj_utils::TrajPoints traj_data;
				fillTrajPointsMsg(traj_data);
				traj_points_pub_.publish(traj_data);
			}
		}
	}

	void PlannerManager::execFSMCB(const ros::TimerEvent&)
	{
		exec_timer_.stop();

		std_msgs::Empty heartbeat_msg;
    	heartbeat_pub_.publish(heartbeat_msg);
		
		#if 1
			static int fsm_num = 0;
			fsm_num++;
			if (fsm_num == 100)
			{
				printFSMExecState();
				if (!odom_received_)
					cout << "no odom" << endl;
				if (!target_received_)
					cout << "wait for goal" << endl;
				fsm_num = 0;
			}
		#endif

		#if 0
			static int fsm_num = 0, num = 0;
			fsm_num++;
			std::vector<Eigen::Vector3d> obstaclesPos, obstaclesVel, obstaclesSize;
			if (!config_.use_fake_detector)
			{
				map_->getDynamicObstacles(obstaclesPos, obstaclesVel, obstaclesSize);
			}

			num += obstaclesPos.size();

			if (fsm_num == 100)
			{
				fsm_num = 0;
				cout << "dynamic_obj_num: " << num << endl;
			}			
		#endif

		switch (exec_state_)
		{
			case INIT:
			{
				if (!odom_received_)
				{
					goto force_return;
				}
				changeFSMExecState(WAIT_TARGET, "FSM");
				break;
			}

			case WAIT_TARGET:
			{
				if (!target_received_)
					goto force_return;
				else
				{
					changeFSMExecState(GEN_NEW_TRAJ, "FSM");
				}
				
				break;
			}

			case GEN_NEW_TRAJ:
			{
				if (planFromCurrentPos(10))
				{
					changeFSMExecState(EXEC_TRAJ, "FSM");
				}
				else
				{
					changeFSMExecState(GEN_NEW_TRAJ, "FSM");
				}

				break;
			}

			case REPLAN_TRAJ:
			{
				if (planFromLocalTraj(1))
				{
					changeFSMExecState(EXEC_TRAJ, "FSM");
					flag_escape_emergency_ = true;
				}
				else
				{
					changeFSMExecState(REPLAN_TRAJ, "FSM");
				}

				break;
			}

			case EXEC_TRAJ:
			{
				/* determine if need to replan */
				LocalTrajData *info = &traj_.local_traj;
				exec_time_ = info->traj.findNearestTime(curr_pos_);
				double t_cur = exec_time_;
				t_cur = min(info->duration, t_cur);

				bool touch_the_goal = ((local_target_pt_ - final_goal_).norm() < 1e-2);

				const PtsChk_t* chk_ptr = &traj_.local_traj.pts_chk;
				
				bool close_to_current_traj_end = (chk_ptr->size() >= 1 && chk_ptr->back().size() >= 1) ? (chk_ptr->back().back().first - t_cur) < config_.emergency_thresh_time : false;

				if (mondifyInCollisionFinalGoal()) // case 1: find that current goal is in obstacles
				{
					// pass
				}
				else if ((t_cur > info->duration - 1e-2) && touch_the_goal) // case 2: the final waypoint reached
				{
					have_target_ = false;
					target_received_ = false;
					flight_path_active_ = false;

					/* The navigation task completed */
					changeFSMExecState(WAIT_TARGET, "FSM");
				}
				else if (t_cur > config_.replan_thresh || (!touch_the_goal && close_to_current_traj_end)) // case 3: time to perform next replan
				{
					changeFSMExecState(REPLAN_TRAJ, "FSM");
				}

				break;
			}

			case EMERGENCY_STOP:
			{
				if (flag_escape_emergency_) // Avoiding repeated calls
				{
					emergencyStop(curr_pos_);
				}
				else
				{
					if (curr_vel_.norm() < 0.1)
						changeFSMExecState(GEN_NEW_TRAJ, "FSM");
				}

				flag_escape_emergency_ = false;
				break;
			}

			default:
				break;
		}

	force_return:;
    	exec_timer_.start();
	}

	void PlannerManager::checkCollisionCB(const ros::TimerEvent&)
	{
		/* --------- collision check data ---------- */
		LocalTrajData *info = &traj_.local_traj;
		
		const double t_cur = exec_time_;
		PtsChk_t pts_chk = info->pts_chk;

		if (exec_state_ == WAIT_TARGET || info->traj_id <= 0)
			return;

		/* ---------- check trajectory ---------- */
		double t_temp = t_cur; // t_temp will be changed in the next function!
		int i_start = info->traj.locatePieceIdx(t_temp);

		if (i_start >= (int)pts_chk.size())
		{
			return;
		}
		size_t j_start = 0;
		for (; i_start < (int)pts_chk.size(); ++i_start)
		{
			for (j_start = 0; j_start < pts_chk[i_start].size(); ++j_start)
			{
				if (pts_chk[i_start][j_start].first > t_cur)
				{
					goto find_ij_start;
				}
			}
		}
	find_ij_start:;

		const bool touch_the_end = ((local_target_pt_ - final_goal_).norm() < 1e-2);
		size_t i_end = touch_the_end ? pts_chk.size() : pts_chk.size() * 3 / 4;
		for (size_t i = i_start; i < i_end; ++i)
		{
			for (size_t j = j_start; j < pts_chk[i].size(); ++j)
			{
				double t = pts_chk[i][j].first;
				Eigen::Vector3d p = pts_chk[i][j].second;

				bool dangerous = false;
				dangerous |= map_->isInflatedOccupied(p);

				if (dangerous)
				{
					/* Handle the collided case immediately */
					if (planFromLocalTraj()) // Make a chance
					{
						ROS_INFO("Plan success when detect collision. %f", t / info->duration);
						changeFSMExecState(EXEC_TRAJ, "SAFETY");
						return;
					}
					else
					{
						if (t - t_cur < config_.emergency_thresh_time)
						{
							ROS_WARN("Emergency stop! time=%f", t - t_cur);
							changeFSMExecState(EMERGENCY_STOP, "SAFETY");
						}
						else
						{
							ROS_WARN("current traj in collision, replan.");
							changeFSMExecState(REPLAN_TRAJ, "SAFETY");
						}
						return;
					}
					break;
				}
			}
			j_start = 0;
		}
	}

	void PlannerManager::goalCB(const geometry_msgs::PoseStamped::ConstPtr& msg)
	{
		if(config_.planner_mode == Config::PlannerMode::MODE_PLANNER)
		{
			if (msg->pose.position.z < -0.1)
				return;

			goal_ = *msg;

			ROS_INFO("Received goal: %f, %f, %f", msg->pose.position.x, msg->pose.position.y, 1.0);

			Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, 1.0);
			resetFlightPath();
			resetPlannedPath();
			if (planNextWaypoint(end_wp))
			{
				target_received_ = true;
				flight_path_active_ = true;
			}
			else
			{
				flight_path_active_ = false;
			}
		}
		else if(config_.planner_mode == Config::PlannerMode::MODE_TEST_PLANNER)
		{
			static int goal_count = 0;
			static vector<Eigen::Vector3d> start_and_goal(2);

			goal_count++;
			start_and_goal[goal_count-1] = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

			if(goal_count == 2)
			{
				goal_count = 0;

				Eigen::Vector3d zero(0, 0, 0);
				planFromGivenPoints(start_and_goal[0], zero, zero, start_and_goal[1], zero);
			}
		}
		else
		{
			ROS_ERROR("Invaild PLanner Mode!!!");
		}
	}

	void PlannerManager::odomCB(const nav_msgs::Odometry::ConstPtr &odom)
	{
		odom_ = *odom;
		
		curr_pos_(0) = odom_.pose.pose.position.x;
		curr_pos_(1) = odom_.pose.pose.position.y;
		curr_pos_(2) = odom_.pose.pose.position.z;

		curr_vel_(0) = odom_.twist.twist.linear.x;
    	curr_vel_(1) = odom_.twist.twist.linear.y;
    	curr_vel_(2) = odom_.twist.twist.linear.z;
		
		if (!odom_received_)
		{
			odom_received_ = true;
		}

		appendFlightPathPoint();
	}

	void PlannerManager::resetFlightPath()
	{
		flight_path_.clear();
		visualization_->displayFlightPathList(flight_path_, 0.12, 0);
	}

	void PlannerManager::appendFlightPathPoint()
	{
		if (!flight_path_active_)
		{
			return;
		}

		Eigen::Vector3d pos = curr_pos_;

		if (!flight_path_.empty())
		{
			if ((pos - flight_path_.back()).squaredNorm() < 0.0025)
			{
				visualization_->displayFlightPathList(flight_path_, 0.12, 0);
				return;
			}
		}

		flight_path_.push_back(pos);
		visualization_->displayFlightPathList(flight_path_, 0.12, 0);
	}

	void PlannerManager::resetPlannedPath()
	{
		planned_path_.clear();
		visualization_->displayPlannedPathList(planned_path_, 0.12, 0);
	}

	void PlannerManager::updatePlannedPathWithLocalTraj(const poly_traj::Trajectory &traj)
	{
		if (traj.getPieceNum() <= 0)
		{
			return;
		}

		const Eigen::Vector3d start_pos = traj.getPos(0.0);
		if (!planned_path_.empty())
		{
			int nearest_idx = 0;
			double nearest_dist = (planned_path_.front() - start_pos).squaredNorm();
			for (int i = 1; i < (int)planned_path_.size(); ++i)
			{
				const double dist = (planned_path_[i] - start_pos).squaredNorm();
				if (dist < nearest_dist)
				{
					nearest_dist = dist;
					nearest_idx = i;
				}
			}

			planned_path_.erase(planned_path_.begin() + nearest_idx + 1, planned_path_.end());
		}

		const double step_size_t = 0.1;
		const double duration = traj.getTotalDuration();
		for (double t = 0.0; t < duration; t += step_size_t)
		{
			Eigen::Vector3d pt = traj.getPos(t);
			if (planned_path_.empty() || (pt - planned_path_.back()).squaredNorm() > 1e-6)
			{
				planned_path_.push_back(pt);
			}
		}

		Eigen::Vector3d end_pos = traj.getPos(duration);
		if (planned_path_.empty() || (end_pos - planned_path_.back()).squaredNorm() > 1e-6)
		{
			planned_path_.push_back(end_pos);
		}

		visualization_->displayPlannedPathList(planned_path_, 0.12, 0);
	}

	void PlannerManager::printFSMExecState()
	{
		static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

		cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
	}

	void PlannerManager::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
	{
		static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
		int pre_s = int(exec_state_);
		
		exec_state_ = new_state;
		
		cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
	}

	bool PlannerManager::mondifyInCollisionFinalGoal()
	{
		if (config_.use_diffusion_init)
		{
			return false;
		}

		if (map_->isInflatedOccupied(final_goal_))
		{
			Eigen::Vector3d orig_goal = final_goal_;
			double t_step = map_->getRes() / config_.max_vel;
			for (double t = traj_.global_traj.duration; t > 0; t -= t_step)
			{
				Eigen::Vector3d pt = traj_.global_traj.traj.getPos(t);
				if (!map_->isInflatedOccupied(pt))
				{
					if (planNextWaypoint(pt)) // final_goal_=pt inside if success
					{
						ROS_INFO("Current in-collision waypoint (%.3f, %.3f %.3f) has been modified to (%.3f, %.3f %.3f)",
								orig_goal(0), orig_goal(1), orig_goal(2), final_goal_(0), final_goal_(1), final_goal_(2));
						return true;
					}
				}

				if (t <= t_step)
				{
					ROS_ERROR("Can't find any collision-free point on global traj.");
				}
			}
		}

		return false;
	}

	bool PlannerManager::planNextWaypoint(const Eigen::Vector3d next_wp)
	{
		bool success = false;

		if (config_.use_diffusion_init)
		{
			if (!diffusion_planner_)
			{
				ROS_ERROR("[PlannerManager] Diffusion planner is not initialized.");
				return false;
			}

			final_goal_ = next_wp;
			have_target_ = true;
			have_new_target_ = true;
			success = true;

			std::vector<Eigen::Vector3d> goal_path;
			goal_path.push_back(curr_pos_);
			goal_path.push_back(final_goal_);
			visualization_->displayGlobalPathList(goal_path, 0.1, 0);

			if (exec_state_ != WAIT_TARGET)
			{
				while (exec_state_ != EXEC_TRAJ)
				{
					ros::spinOnce();
					ros::Duration(0.001).sleep();
				}

				changeFSMExecState(REPLAN_TRAJ, "TRIG");
			}

			return success;
		}

		std::vector<Eigen::Vector3d> one_pt_wps;
		one_pt_wps.push_back(next_wp);

		success = global_planner_->planGlobalTraj(curr_pos_, curr_vel_, 
													Eigen::Vector3d::Zero(),
													one_pt_wps, Eigen::Vector3d::Zero(),
													Eigen::Vector3d::Zero());

		if (success)
		{
			final_goal_ = next_wp;

			/*** display ***/
			constexpr double step_size_t = 0.1;
			int i_end = floor(traj_.global_traj.duration / step_size_t);
			vector<Eigen::Vector3d> gloabl_traj(i_end);
			for (int i = 0; i < i_end; i++)
			{
				gloabl_traj[i] = traj_.global_traj.traj.getPos(i * step_size_t);
			}
			
			have_target_ = true;
			have_new_target_ = true;

			if (exec_state_ != WAIT_TARGET)
			{
				while (exec_state_ != EXEC_TRAJ)
				{
					ros::spinOnce();
					ros::Duration(0.001).sleep();
				}
				
				changeFSMExecState(REPLAN_TRAJ, "TRIG");
			}
					
			visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
		}
		else
		{
			ROS_ERROR("Unable to generate global trajectory!");
		}

		return success;
	}

	bool PlannerManager::planFromCurrentPos(const int trial_times)
	{
		start_pt_ = curr_pos_;
		start_vel_ = curr_vel_;
		start_acc_.setZero();

		bool flag_random_poly_init = false;

		for (int i = 0; i < trial_times; i++)
		{
			if (callReboundReplan(true, flag_random_poly_init))
			{
				return true;
			}

			flag_random_poly_init = true;
		}

		return false;
	}

	bool PlannerManager::planFromLocalTraj(const int trial_times /*=1*/)
	{
		LocalTrajData *info = &traj_.local_traj;
		double t_cur = exec_time_;

		start_pt_ = info->traj.getPos(t_cur);
		start_vel_ = info->traj.getVel(t_cur);
		start_acc_ = info->traj.getAcc(t_cur);

		bool success = callReboundReplan(false, false);

		if (!success)
		{
			success = callReboundReplan(true, false);
			if (!success)
			{
				for (int i = 0; i < trial_times; i++)
				{
					success = callReboundReplan(true, true);
					if (success)
						break;
				}

				if (!success)
				{
					return false;
				}
			}
		}

		return true;
	}

	bool PlannerManager::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
	{
		if (config_.use_diffusion_init)
		{
			local_target_pt_ = final_goal_;
			local_target_vel_.setZero();
			touch_goal_ = false;
		}
		else
		{
			local_planner_->getNextLocalTarget(config_.planning_horizen, start_pt_, final_goal_,
											   local_target_pt_, local_target_vel_, touch_goal_);
		}
		
		#if 0
			int conut = 1;
			vector<Eigen::Vector3d> local_traj;
			local_traj.push_back(local_target_pt_);
			
			while(conut--)
			{
				start_pt_ = local_target_pt_;
				start_vel_ = local_target_vel_;
				start_acc_.setZero();

				local_planner_->getNextLocalTarget(config_.planning_horizen, start_pt_, final_goal_,
										   		   local_target_pt_, local_target_vel_, touch_goal_);
				
				local_traj.push_back(local_target_pt_);
			}

			visualization_->displayLocalPathList(local_traj, 0.1, 0);
		#endif

		bool plan_success = reboundReplan(start_pt_, start_vel_, start_acc_,
										  local_target_pt_, local_target_vel_,
										  (have_new_target_ || flag_use_poly_init),
										  flag_randomPolyTraj, touch_goal_);

		have_new_target_ = false;

		if (plan_success)
		{
			traj_utils::PolyTraj poly_msg;
			
			fillPolyTrajMsg(poly_msg);
			poly_traj_pub_.publish(poly_msg);

			traj_.local_traj.traj.samplePoints(0.001);

			exec_time_ = 0;
		}

		return plan_success;
	}

	bool PlannerManager::reboundReplan(const Eigen::Vector3d &start_pt,
									   const Eigen::Vector3d &start_vel,
      								   const Eigen::Vector3d &start_acc,
									   const Eigen::Vector3d &local_target_pt,
      								   const Eigen::Vector3d &local_target_vel,
									   const bool flag_polyInit,
      								   const bool flag_randomPolyTraj,
									   const bool touch_goal)
	{
		ros::Time t_start = ros::Time::now();
		ros::Duration t_init, t_opt;
		static int count = 0;
		
		cout << "\033[47;30m\n[" << t_start << "] Drone Replan " << count++ << "\033[0m" << endl;

		double ts = config_.polyTraj_piece_length / config_.max_vel * 2;

		poly_traj::MinJerkOpt initMJO;
		bool effective_touch_goal = touch_goal;
		bool init_success = false;
		if (config_.use_diffusion_init)
		{
			init_success = computeDiffusionInitState(start_pt, start_vel, start_acc, initMJO, effective_touch_goal);
		}
		else
		{
			init_success = computeInitState(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
											flag_polyInit, flag_randomPolyTraj, ts, initMJO);
		}

		if (!init_success)
		{
			return false;
		}

		ploy_traj_opt_->setIfTouchGoal(effective_touch_goal);

		Eigen::MatrixXd cstr_pts = initMJO.getInitConstraintPoints(config_.constraint_points_perPiece);
		vector<std::pair<int, int>> segments;
		if (ploy_traj_opt_->finelyCheckAndSetConstraintPoints(segments, initMJO, true) == PolyTrajOptimizer::CHK_RET::ERR)
		{
			cout << "finelyCheckAndSetConstraintPoints" << endl;
			return false;
		}

		t_init = ros::Time::now() - t_start;

		cout << "size segments:" << segments.size() << endl;

		std::vector<Eigen::Vector3d> point_set;
		for (int i = 0; i < cstr_pts.cols(); ++i)
		point_set.push_back(cstr_pts.col(i));
		visualization_->displayInitPathList(point_set, 0.2, 0);

		t_start = ros::Time::now();

		bool flag_success = false;
		double final_cost = 0;
		
		poly_traj::MinJerkOpt best_MJO;
		poly_traj::Trajectory initTraj = initMJO.getTraj();
		int PN = initTraj.getPieceNum();
		Eigen::MatrixXd all_pos = initTraj.getPositions();
		Eigen::MatrixXd innerPts = all_pos.block(0, 1, 3, PN - 1);
		
		Eigen::Matrix<double, 3, 3> headState, tailState;

		headState << initTraj.getJuncPos(0), initTraj.getJuncVel(0), initTraj.getJuncAcc(0);
		tailState << initTraj.getJuncPos(PN), initTraj.getJuncVel(PN), initTraj.getJuncAcc(PN);
		
		flag_success = ploy_traj_opt_->optimizeTrajectory(headState, tailState,
														  innerPts, initTraj.getDurations(), final_cost);
		best_MJO = ploy_traj_opt_->getMinJerkOpt();

		t_opt = ros::Time::now() - t_start;

		cout << "Success=" << (flag_success ? "yes" : "no") << endl;
		
		if (flag_success)
		{
			static double sum_time = 0;
			static int count_success = 0;
			count = 0;
			sum_time += (t_init + t_opt).toSec();
			count_success++;
			
			printf("Time:\033[42m%.3fms,\033[0m init:%.3fms, optimize:%ldms, avg=%.3fms\n",
					(t_init + t_opt).toSec() * 1000, t_init.toSec() * 1000, t_opt.toNSec(), sum_time / count_success * 1000);

			setLocalTrajFromOpt(best_MJO, effective_touch_goal);
			
			cstr_pts = best_MJO.getInitConstraintPoints(config_.constraint_points_perPiece);
			visualization_->displayOptimalList(cstr_pts, 0);

			continous_failures_count_ = 0;
		}
		else
		{
			cstr_pts = ploy_traj_opt_->getMinJerkOpt().getInitConstraintPoints(config_.constraint_points_perPiece);
			
			visualization_->displayFailedList(cstr_pts, 0);

			continous_failures_count_++;
		}

		return flag_success;
	}

	devdiffusion::trt::Vec3Sequence PlannerManager::buildDiffusionHistory(const Eigen::Vector3d& start_pt) const
	{
		devdiffusion::trt::Vec3Sequence history;
		if (diffusion_history_len_ <= 0)
		{
			return history;
		}

		history.reserve(diffusion_history_len_);
		auto toVec3 = [](const Eigen::Vector3d& p) {
			return devdiffusion::trt::Vec3{
				static_cast<float>(p(0)),
				static_cast<float>(p(1)),
				static_cast<float>(p(2))};
		};

		if (traj_.local_traj.traj_id <= 0 || traj_.local_traj.duration <= 1e-5 || exec_time_ <= 1e-5)
		{
			history.assign(diffusion_history_len_, toVec3(start_pt));
			return history;
		}

		const double dt = std::max(config_.diffusion_point_dt, 1e-3);
		const double end_t = std::min(std::max(exec_time_, 0.0), traj_.local_traj.duration);
		const double first_t = std::max(0.0, end_t - (diffusion_history_len_ - 1) * dt);
		const Eigen::Vector3d pad_pt = traj_.local_traj.traj.getPos(first_t);

		for (int i = 0; i < diffusion_history_len_; ++i)
		{
			const double raw_t = end_t - (diffusion_history_len_ - 1 - i) * dt;
			const double t = std::max(raw_t, first_t);
			const Eigen::Vector3d p = (raw_t < first_t) ? pad_pt : traj_.local_traj.traj.getPos(t);
			history.push_back(toVec3(p));
		}

		return history;
	}

	devdiffusion::trt::Vec3Sequence PlannerManager::computeDiffusionEsdfGradient(
		const devdiffusion::trt::Vec3Sequence& x_t_world,
		devdiffusion::trt::GradientSpace gradient_space) const
	{
		devdiffusion::trt::Vec3Sequence gradients;
		gradients.reserve(x_t_world.size());

		const auto& stats = diffusion_planner_->config().stats;
		for (const auto& p : x_t_world)
		{
			Eigen::Vector3d pos(p[0], p[1], p[2]);
			Eigen::Vector3d esdf_grad = Eigen::Vector3d::Zero();
			double dist = 0.0;
			if (map_)
			{
				dist = map_->getDistanceWithGradTrilinear(pos, esdf_grad);
			}

			Eigen::Vector3d cost_grad = Eigen::Vector3d::Zero();
			if (std::isfinite(dist) && dist < config_.diffusion_obs_clearance && esdf_grad.allFinite())
			{
				const double err = config_.diffusion_obs_clearance - dist;
				cost_grad = -config_.diffusion_obs_weight * 3.0 * err * err * esdf_grad;
			}

			if (gradient_space == devdiffusion::trt::GradientSpace::kNormalized)
			{
				cost_grad(0) *= stats.pos_std[0];
				cost_grad(1) *= stats.pos_std[1];
				cost_grad(2) *= stats.pos_std[2];
			}

			gradients.push_back(devdiffusion::trt::Vec3{
				static_cast<float>(cost_grad(0)),
				static_cast<float>(cost_grad(1)),
				static_cast<float>(cost_grad(2))});
		}

		return gradients;
	}

	bool PlannerManager::computeDiffusionInitState(const Eigen::Vector3d &start_pt,
												   const Eigen::Vector3d &start_vel,
												   const Eigen::Vector3d &start_acc,
												   poly_traj::MinJerkOpt &initMJO,
												   bool &touch_goal)
	{
		if (!diffusion_planner_ || !diffusion_planner_->IsInitialized())
		{
			ROS_ERROR("[PlannerManager] Diffusion planner is not initialized.");
			return false;
		}

		auto toVec3 = [](const Eigen::Vector3d& p) {
			return devdiffusion::trt::Vec3{
				static_cast<float>(p(0)),
				static_cast<float>(p(1)),
				static_cast<float>(p(2))};
		};
		auto toEigen = [](const devdiffusion::trt::Vec3& p) {
			return Eigen::Vector3d(p[0], p[1], p[2]);
		};

		const devdiffusion::trt::Vec3Sequence history_world = buildDiffusionHistory(start_pt);
		std::vector<Eigen::Vector3d> history_pts;
		history_pts.reserve(history_world.size());
		for (const auto& p : history_world)
		{
			history_pts.push_back(toEigen(p));
		}
		visualization_->displayDiffusionHistoryPathList(history_pts, 0.16, 0);

		devdiffusion::trt::PlannerResult result;
		try
		{
			result = diffusion_planner_->Infer(
				toVec3(start_pt),
				toVec3(final_goal_),
				history_world,
				[this](const devdiffusion::trt::PlannerRequest&,
					   int,
					   int,
					   const devdiffusion::trt::Vec3Sequence& x_t_world,
					   devdiffusion::trt::GradientSpace gradient_space) {
					return computeDiffusionEsdfGradient(x_t_world, gradient_space);
				});
		}
		catch (const std::exception& e)
		{
			ROS_ERROR("[PlannerManager] Diffusion inference exception: %s", e.what());
			return false;
		}

		std::vector<Eigen::Vector3d> diffusion_local_pts;
		diffusion_local_pts.reserve(result.trajectory_world.size() + 1);
		diffusion_local_pts.push_back(start_pt);
		for (const auto& p : result.trajectory_world)
		{
			diffusion_local_pts.push_back(toEigen(p));
		}
		visualization_->displayDiffusionLocalPathList(diffusion_local_pts, 0.14, 0);

		std::vector<Eigen::Vector3d> pts;
		std::vector<double> times;
		pts.push_back(start_pt);
		times.push_back(0.0);

		const double dt = std::max(config_.diffusion_point_dt, 1e-3);
		const double sample_dt = std::max(config_.diffusion_init_sample_dt, dt);
		const int sample_stride = std::max(1, (int)std::round(sample_dt / dt));
		const double min_sample_dist = std::max(config_.diffusion_min_sample_dist, 1e-3);
		const double max_turn_angle = std::max(config_.diffusion_max_turn_angle, 1e-3);
		for (int i = 0; i < (int)result.trajectory_world.size(); ++i)
		{
			const auto& p = result.trajectory_world[i];
			Eigen::Vector3d pt(p[0], p[1], p[2]);
			if (!pt.allFinite())
			{
				continue;
			}

			const double t = (i + 1) * dt;
			const bool is_last = (i == (int)result.trajectory_world.size() - 1);
			if (!is_last && ((i + 1) % sample_stride != 0))
			{
				continue;
			}

			if ((pt - pts.back()).norm() < min_sample_dist)
			{
				continue;
			}

			if (pts.size() >= 2)
			{
				const Eigen::Vector3d prev_dir = pts.back() - pts[pts.size() - 2];
				const Eigen::Vector3d next_dir = pt - pts.back();
				if (prev_dir.norm() > 1e-3 && next_dir.norm() > 1e-3)
				{
					const double cos_angle = std::max(-1.0, std::min(1.0, prev_dir.normalized().dot(next_dir.normalized())));
					if (!is_last && std::acos(cos_angle) > max_turn_angle)
					{
						continue;
					}
				}
			}

			pts.push_back(pt);
			times.push_back(t);
		}

		if (pts.size() < 2)
		{
			pts.push_back(final_goal_);
			times.push_back(dt);
		}

		while ((int)pts.size() < std::max(config_.diffusion_min_piece_num + 1, 2))
		{
			const int last = (int)pts.size() - 1;
			const Eigen::Vector3d mid = 0.5 * (pts[last - 1] + pts[last]);
			const double mid_t = 0.5 * (times[last - 1] + times[last]);
			pts.insert(pts.begin() + last, mid);
			times.insert(times.begin() + last, mid_t);
		}

		const Eigen::Vector3d tail_pos = pts.back();
		Eigen::Vector3d tail_vel = Eigen::Vector3d::Zero();
		touch_goal = (tail_pos - final_goal_).norm() < config_.diffusion_goal_tolerance;
		if (!touch_goal && pts.size() >= 2)
		{
			const double last_dt = std::max(times.back() - times[times.size() - 2], 1e-3);
			tail_vel = (pts.back() - pts[pts.size() - 2]) / last_dt;
			const double max_tail_vel = std::max(config_.max_vel, 1e-3);
			if (tail_vel.norm() > max_tail_vel)
			{
				tail_vel = tail_vel.normalized() * max_tail_vel;
			}
		}
		local_target_pt_ = tail_pos;
		local_target_vel_ = tail_vel;
		touch_goal_ = touch_goal;

		Eigen::Matrix3d headState, tailState;
		headState << start_pt, start_vel, start_acc;
		tailState << tail_pos, tail_vel, Eigen::Vector3d::Zero();

		const int init_piece_nums = (int)pts.size() - 1;
		Eigen::MatrixXd init_innerPs(3, init_piece_nums - 1);
		Eigen::VectorXd init_piece_dur_vec(init_piece_nums);
		const double des_vel = std::max(config_.max_vel / 1.5, 1e-3);
		for (int i = 0; i < init_piece_nums - 1; ++i)
		{
			init_innerPs.col(i) = pts[i + 1];
		}
		for (int i = 0; i < init_piece_nums; ++i)
		{
			const double time_dt = std::max(times[i + 1] - times[i], 1e-3);
			const double vel_dt = (pts[i + 1] - pts[i]).norm() / des_vel;
			init_piece_dur_vec(i) = std::max(time_dt, vel_dt);
		}

		initMJO.reset(headState, tailState, init_piece_nums);
		initMJO.generate(init_innerPs, init_piece_dur_vec);
		poly_traj::Trajectory initTraj = initMJO.getTraj();

		int piece_nums = round((headState.col(0) - tailState.col(0)).norm() / config_.polyTraj_piece_length);
		piece_nums = std::max(piece_nums, std::max(config_.diffusion_min_piece_num, 2));

		Eigen::MatrixXd innerPs(3, piece_nums - 1);
		Eigen::VectorXd piece_dur_vec = Eigen::VectorXd::Constant(
			piece_nums, config_.polyTraj_piece_length / std::max(config_.max_vel, 1e-3) * 2.0);

		const double init_total_dur = std::max(initTraj.getTotalDuration(), 1e-3);
		for (int i = 0; i < piece_nums - 1; ++i)
		{
			const double t = init_total_dur * (i + 1) / piece_nums;
			innerPs.col(i) = initTraj.getPos(t);
		}

		initMJO.reset(headState, tailState, piece_nums);
		initMJO.generate(innerPs, piece_dur_vec);
		ROS_INFO("[PlannerManager] Diffusion init generated %d raw points, selected %d points, final pieces=%d in %.2f ms, touch_goal=%d",
				 (int)result.trajectory_world.size(), (int)pts.size(), piece_nums, result.infer_ms, touch_goal);
		return true;
	}

	bool PlannerManager::computeInitState(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, 
										  const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt, 
										  const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
										  const bool flag_randomPolyTraj, const double &ts,
										  poly_traj::MinJerkOpt &initMJO)
	{
		static bool flag_first_call = true;

		if (flag_first_call || flag_polyInit) /*** case 1: polynomial initialization ***/
		{
			flag_first_call = false;

			/* basic params */
			Eigen::Matrix3d headState, tailState;
			Eigen::MatrixXd innerPs;
			Eigen::VectorXd piece_dur_vec;
			int piece_nums;
			
			constexpr double init_of_init_totaldur = 2.0;
			
			headState << start_pt, start_vel, start_acc;
			tailState << local_target_pt, local_target_vel, Eigen::Vector3d::Zero();

			/* determined or random inner point */
			if (!flag_randomPolyTraj)
			{
				if (innerPs.cols() != 0)
				{
					ROS_ERROR("innerPs.cols() != 0");
				}

				piece_nums = 1;
				piece_dur_vec.resize(1);
				piece_dur_vec(0) = init_of_init_totaldur;
			}
			else
			{
				Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
				Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
				innerPs.resize(3, 1);
				innerPs = (start_pt + local_target_pt) / 2 +
						(((double)rand()) / RAND_MAX - 0.5) *
							(start_pt - local_target_pt).norm() *
							horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
						(((double)rand()) / RAND_MAX - 0.5) *
							(start_pt - local_target_pt).norm() *
							vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);

				piece_nums = 2;
				piece_dur_vec.resize(2);
				piece_dur_vec = Eigen::Vector2d(init_of_init_totaldur / 2, init_of_init_totaldur / 2);
			}

			/* generate the init of init trajectory */
			initMJO.reset(headState, tailState, piece_nums);
			initMJO.generate(innerPs, piece_dur_vec);
			poly_traj::Trajectory initTraj = initMJO.getTraj();

			/* generate the real init trajectory */
			// 给初始轨迹进行分段，并按给定ts分配时间
			// piece_nums 决定优化变量P的维度，即：大段 N 的个数
			piece_nums = round((headState.col(0) - tailState.col(0)).norm() / config_.polyTraj_piece_length);
			if (piece_nums < 2)
				piece_nums = 2;
			double piece_dur = init_of_init_totaldur / (double)piece_nums;
			piece_dur_vec.resize(piece_nums);
			piece_dur_vec = Eigen::VectorXd::Constant(piece_nums, ts);
			innerPs.resize(3, piece_nums - 1);
			int id = 0;
			double t_s = piece_dur, t_e = init_of_init_totaldur - piece_dur / 2;
			for (double t = t_s; t < t_e; t += piece_dur)
			{
				innerPs.col(id++) = initTraj.getPos(t);
			}
			if (id != piece_nums - 1)
			{
				ROS_ERROR("Should not happen! x_x");
				return false;
			}
			initMJO.reset(headState, tailState, piece_nums);
			initMJO.generate(innerPs, piece_dur_vec);
		}
		else /*** case 2: initialize from previous optimal trajectory ***/
		{
			if (traj_.global_traj.last_glb_t_of_lc_tgt < 0.0)
			{
				ROS_ERROR("You are initialzing a trajectory from a previous optimal trajectory, but no previous trajectories up to now.");
				return false;
			}

			/* the trajectory time system is a little bit complicated... */
			// passed_t_on_lctraj 局部轨迹已经执行了多少时间
			// t_to_lc_end 还有多少时间没有执行
			double passed_t_on_lctraj = exec_time_;
			double t_to_lc_end = traj_.local_traj.duration - passed_t_on_lctraj;
			if (t_to_lc_end < 0)
			{
				ROS_INFO("t_to_lc_end < 0, exit and wait for another call.");
				return false;
			}
			// t_to_lc_tgt 到下一个新局部目标点的总时长
			double t_to_lc_tgt = t_to_lc_end +
								(traj_.global_traj.glb_t_of_lc_tgt - traj_.global_traj.last_glb_t_of_lc_tgt);
			int piece_nums = ceil((start_pt - local_target_pt).norm() / config_.polyTraj_piece_length);
			if (piece_nums < 2)
				piece_nums = 2;

			Eigen::Matrix3d headState, tailState;
			Eigen::MatrixXd innerPs(3, piece_nums - 1);
			Eigen::VectorXd piece_dur_vec = Eigen::VectorXd::Constant(piece_nums, t_to_lc_tgt / piece_nums);
			headState << start_pt, start_vel, start_acc;
			tailState << local_target_pt, local_target_vel, Eigen::Vector3d::Zero();

			double t = piece_dur_vec(0);
			for (int i = 0; i < piece_nums - 1; ++i)
			{	
				// 使用上次局部规划轨迹的点
				if (t < t_to_lc_end)
				{
					innerPs.col(i) = traj_.local_traj.traj.getPos(t + passed_t_on_lctraj);
				}
				// 使用全局轨迹的点
				else if (t <= t_to_lc_tgt)
				{
					double glb_t = t - t_to_lc_end + traj_.global_traj.last_glb_t_of_lc_tgt - traj_.global_traj.global_start_time;
					innerPs.col(i) = traj_.global_traj.traj.getPos(glb_t);
				}
				else
				{
					ROS_ERROR("Should not happen! x_x 0x88 t=%.2f, t_to_lc_end=%.2f, t_to_lc_tgt=%.2f", t, t_to_lc_end, t_to_lc_tgt);
				}

				t += piece_dur_vec(i + 1);
			}

			initMJO.reset(headState, tailState, piece_nums);
			initMJO.generate(innerPs, piece_dur_vec);
		}

		return true;
	}

	bool PlannerManager::setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal)
	{
		poly_traj::Trajectory traj = opt.getTraj();
		Eigen::MatrixXd cps = opt.getInitConstraintPoints(config_.constraint_points_perPiece);
		PtsChk_t pts_to_check;
		bool ret = ploy_traj_opt_->computePointsToCheck(traj, ConstraintPoints::two_thirds_id(cps, touch_goal), pts_to_check);
		
		if (ret && pts_to_check.size() >= 1 && pts_to_check.back().size() >= 1)
		{
			local_planner_->setLocalTraj(traj, pts_to_check, ros::Time::now().toSec());
			updatePlannedPathWithLocalTraj(traj);
		}

		return ret;
	}

	void PlannerManager::emergencyStop(Eigen::Vector3d stop_pos)
	{
		auto ZERO = Eigen::Vector3d::Zero();
		Eigen::Matrix<double, 3, 3> headState, tailState;
		headState << stop_pos, ZERO, ZERO;
		tailState = headState;
		poly_traj::MinJerkOpt stopMJO;
		stopMJO.reset(headState, tailState, 2);
		stopMJO.generate(stop_pos, Eigen::Vector2d(1.0, 1.0));

		setLocalTrajFromOpt(stopMJO, false);

		traj_utils::PolyTraj poly_msg;
		fillPolyTrajMsg(poly_msg);
		poly_traj_pub_.publish(poly_msg);
	}

	bool PlannerManager::genPointPairInRange(const Eigen::Vector3d& min_range,
											 const Eigen::Vector3d& max_range,
											 double min_dist,
											 double max_dist,
											 std::mt19937& gen,
											 Eigen::Vector3d& point1,
											 Eigen::Vector3d& point2,
											 int max_tries)
	{
		std::uniform_real_distribution<double> distX(min_range.x(), max_range.x());
		std::uniform_real_distribution<double> distY(min_range.y(), max_range.y());
		std::uniform_real_distribution<double> distZ(min_range.z(), max_range.z());
		std::uniform_real_distribution<double> distLength(min_dist, max_dist);
		std::uniform_real_distribution<double> distDir(-1.0, 1.0);

		for (int i = 0; i < max_tries; ++i) 
		{
			point1 = Eigen::Vector3d(distX(gen), distY(gen), distZ(gen));

			Eigen::Vector3d dir(distDir(gen), distDir(gen), distDir(gen));
			if (dir.norm() == 0.0) 
				continue;
			dir.normalize();

			double d = distLength(gen);
			point2 = point1 + dir * d;

			if ((point2.array() >= min_range.array()).all() &&
				(point2.array() <= max_range.array()).all()) 
			{
				if(map_->isInflatedOccupied(point1) || map_->isInflatedOccupied(point2))
					continue;

				return true;
			}
		}

		return false;
	}
}
