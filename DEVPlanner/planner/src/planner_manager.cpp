#include <planner/planner_manager.h>
#include <mockamap/reqMap.h>

namespace DEVPlanner
{
    PlannerManager::PlannerManager(ros::NodeHandle& nh) 
	: nh_(nh),
	 config_(nh)
    {
        if (config_.use_fake_detector)
        {
			// initialize fake detector
			detector_.reset(new onboardDetector::fakeDetector (nh_));	
			map_.reset(new mapManager::dynamicMap (nh_, false));

			// free map callback
			freeMapTimer_ = nh_.createTimer(ros::Duration(0.01), &PlannerManager::freeMapCB, this);
		}
		else
		{
			this->map_.reset(new mapManager::dynamicMap (this->nh_));
		}

		visualization_.reset(new ego_planner::PlanningVisualization(nh_));

		ploy_traj_opt_.reset(new PolyTrajOptimizer(config_));
    	ploy_traj_opt_->setEnvironment(map_);

		local_planner_.reset(new HorizenSearchLocalPlanner(config_, traj_));
		global_planner_.reset(new MinJerkGlobalPlanner(config_, traj_, local_planner_));

		initPubSub();

		exec_state_ = FSM_EXEC_STATE::INIT;
		flag_escape_emergency_ = true;

    	exec_timer_ = nh.createTimer(ros::Duration(0.01), &PlannerManager::execFSMCB, this);
   		safety_timer_ = nh.createTimer(ros::Duration(0.05), &PlannerManager::checkCollisionCB, this);
    
		map_client = nh.serviceClient<mockamap::reqMap>("reqMap");
		map_req_timer_ = nh.createTimer(ros::Duration(5), &PlannerManager::reqMapCB, this);
	}

	void PlannerManager::initPubSub()
	{
		odomSub_ = nh_.subscribe<nav_msgs::Odometry>(config_.odom_topic, 100, &PlannerManager::odomCB, this,
													 ros::TransportHints().tcpNoDelay());
		goalSub_ = nh_.subscribe(config_.target_topic, 1, &PlannerManager::goalCB, this,
								 ros::TransportHints().tcpNoDelay());

		poly_traj_pub_ = nh_.advertise<traj_utils::PolyTraj>(config_.poly_traj_topic, 10);
    	heartbeat_pub_ = nh_.advertise<std_msgs::Empty>("/heartbeat", 10);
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

	void PlannerManager::reqMapCB(const ros::TimerEvent&)
	{
		mockamap::reqMap req;
		req.request.type = -1;

		if(map_client.call(req))
		{
			exec_timer_.stop();
			safety_timer_.stop();

			this->map_.reset();
			ploy_traj_opt_->delete_map();

			this->map_.reset(new mapManager::dynamicMap (this->nh_));
			ploy_traj_opt_->setEnvironment(map_);
			
			cout << "load new map" << endl;

			exec_timer_.start();
			safety_timer_.start();
		}
	}

	void PlannerManager::execFSMCB(const ros::TimerEvent&)
	{
		exec_timer_.stop();

		std_msgs::Empty heartbeat_msg;
    	heartbeat_pub_.publish(heartbeat_msg);
		
		#if 0
			static int fsm_num = 0;
			fsm_num++;
			if (fsm_num == 100)
			{
				printFSMExecState();
				if (!odom_received_)
					cout << "no odom." << endl;
				if (!target_received_)
					cout << "wait for goal or trigger." << endl;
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
				double t_cur = ros::Time::now().toSec() - info->start_time;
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
		
		const double t_cur = ros::Time::now().toSec() - info->start_time;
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
		if (msg->pose.position.z < -0.1)
			return;

		goal_ = *msg;

		ROS_INFO("Received goal: %f, %f, %f", msg->pose.position.x, msg->pose.position.y, 1.0);

		Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, 1.0);
		if (planNextWaypoint(end_wp))
		{
			target_received_ = true;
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
		double t_cur = ros::Time::now().toSec() - info->start_time;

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
		local_planner_->getNextLocalTarget(config_.planning_horizen, start_pt_, final_goal_,
										   local_target_pt_, local_target_vel_, touch_goal_);
		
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
			
			fillpolyTrajMsg(poly_msg);
			poly_traj_pub_.publish(poly_msg);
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

		ploy_traj_opt_->setIfTouchGoal(touch_goal);
		double ts = config_.polyTraj_piece_length / config_.max_vel * 2;

		poly_traj::MinJerkOpt initMJO;
		if (!computeInitState(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
							flag_polyInit, flag_randomPolyTraj, ts, initMJO))
		{
			return false;
		}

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
			sum_time += (t_init + t_opt).toSec();
			count_success++;
			
			printf("Time:\033[42m%.3fms,\033[0m init:%.3fms, optimize:%ldms, avg=%.3fms\n",
					(t_init + t_opt).toSec() * 1000, t_init.toSec() * 1000, t_opt.toNSec(), sum_time / count_success * 1000);

			setLocalTrajFromOpt(best_MJO, touch_goal);
			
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
			double passed_t_on_lctraj = ros::Time::now().toSec() - traj_.local_traj.start_time;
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
		}

		return ret;
	}

	void PlannerManager::fillpolyTrajMsg(traj_utils::PolyTraj &poly_msg)
	{
		auto data = &traj_.local_traj;
		Eigen::VectorXd durs = data->traj.getDurations();
		int piece_num = data->traj.getPieceNum();

		poly_msg.drone_id = 1;
		poly_msg.traj_id = data->traj_id;
		poly_msg.start_time = ros::Time(data->start_time);
		poly_msg.order = 5; // todo, only support order = 5 now.
		poly_msg.duration.resize(piece_num);
		poly_msg.coef_x.resize(6 * piece_num);
		poly_msg.coef_y.resize(6 * piece_num);
		poly_msg.coef_z.resize(6 * piece_num);
		for (int i = 0; i < piece_num; ++i)
		{
			poly_msg.duration[i] = durs(i);

			poly_traj::CoefficientMat cMat = data->traj.getPiece(i).getCoeffMat();
			int i6 = i * 6;
			for (int j = 0; j < 6; j++)
			{
				poly_msg.coef_x[i6 + j] = cMat(0, j);
				poly_msg.coef_y[i6 + j] = cMat(1, j);
				poly_msg.coef_z[i6 + j] = cMat(2, j);
			}
		}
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
		fillpolyTrajMsg(poly_msg);
		poly_traj_pub_.publish(poly_msg);
	}
}
