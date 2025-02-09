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

		ploy_traj_opt_.reset(new PolyTrajOptimizer(config_));
    	ploy_traj_opt_->setEnvironment(map_);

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
				else
				{
					changeFSMExecState(GEN_NEW_TRAJ, "FSM");
				}
				
				break;
			}

			case GEN_NEW_TRAJ:
			{
				bool success = planFromGlobalTraj(10); // zx-todo
				if (success)
				{
					changeFSMExecState(EXEC_TRAJ, "FSM");
				}
				else
				{
					changeFSMExecState(GEN_NEW_TRAJ, "FSM");
				}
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
			
			// DEBUG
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

	bool plannerManager::planFromGlobalTraj(const int trial_times)
	{
		start_pt_ = currPos_;
		start_vel_ = currVel_;
		start_acc_.setZero();

		bool flag_random_poly_init = true;
		// if (timesOfConsecutiveStateCalls().first == 1)
		// 		flag_random_poly_init = false;
		// else
		// 		flag_random_poly_init = true;

		for (int i = 0; i < trial_times; i++)
		{
			if (callReboundReplan(true, flag_random_poly_init))
			{
				return true;
			}
		}

		return false;
	}

	bool plannerManager::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
	{
		getLocalTarget(config_.planning_horizen, start_pt_, final_goal_,
						local_target_pt_, local_target_vel_,
						touch_goal_);
		
		// DEBUG
		// int conut = 1;
		// vector<Eigen::Vector3d> local_traj;
		// local_traj.push_back(local_target_pt_);
		
		// while(conut--)
		// {
		// 	start_pt_ = local_target_pt_;
		// 	start_vel_ = local_target_vel_;
		// 	start_acc_.setZero();

		// 	getLocalTarget(config_.planning_horizen, start_pt_, final_goal_,
		// 					local_target_pt_, local_target_vel_,
		// 					touch_goal_);
			
		// 	local_traj.push_back(local_target_pt_);
		// }

		// visualization_->displayLocalPathList(local_traj, 0.1, 0);

		bool plan_success = reboundReplan(
			start_pt_, start_vel_, start_acc_,
			local_target_pt_, local_target_vel_,
			(have_new_target_ || flag_use_poly_init),
			flag_randomPolyTraj, touch_goal_);

		have_new_target_ = false;

		if (plan_success)
		{
			// traj_utils::PolyTraj poly_msg;
			// traj_utils::MINCOTraj MINCO_msg;
			// polyTraj2ROSMsg(poly_msg, MINCO_msg);
			// poly_traj_pub_.publish(poly_msg);
			// broadcast_ploytraj_pub_.publish(MINCO_msg);
		}

		return plan_success;
	}

	void plannerManager::getLocalTarget(const double planning_horizen,
										const Eigen::Vector3d &start_pt,
										const Eigen::Vector3d &global_end_pt,
										Eigen::Vector3d &local_target_pos,
										Eigen::Vector3d &local_target_vel,
										bool &touch_goal)
	{
		double t;
		touch_goal = false;

		traj_.global_traj.last_glb_t_of_lc_tgt = traj_.global_traj.glb_t_of_lc_tgt;

		double t_step = planning_horizen / 20 / config_.max_vel;

		// 从上次局部规划的目标点开始找下一个局部目标点
		for (t = traj_.global_traj.glb_t_of_lc_tgt;
			t < (traj_.global_traj.global_start_time + traj_.global_traj.duration);
			t += t_step)
		{
			Eigen::Vector3d pos_t = traj_.global_traj.traj.getPos(t - traj_.global_traj.global_start_time);
			double dist = (pos_t - start_pt).norm();

			if (dist >= planning_horizen)
			{
				local_target_pos = pos_t;
				traj_.global_traj.glb_t_of_lc_tgt = t;
				break;
			}
		}

		// 判断是否到达全局目标点
		if ((t - traj_.global_traj.global_start_time) >= traj_.global_traj.duration - 1e-5 ||
			((traj_.global_traj.glb_t_of_lc_tgt - traj_.global_traj.global_start_time)  >= traj_.global_traj.duration - 1e-5) ) // Last global point
		{
			local_target_pos = global_end_pt;
			traj_.global_traj.glb_t_of_lc_tgt = traj_.global_traj.global_start_time + traj_.global_traj.duration;
			touch_goal = true;
		}

		// 判断是否快要到达全局目标点，如果是则设置目标速度为0,否则设置规划的速度
		if ((global_end_pt - local_target_pos).norm() < (config_.max_vel * config_.max_vel) / (2 * config_.max_acc))
		{
			local_target_vel = Eigen::Vector3d::Zero();
		}
		else
		{
			local_target_vel = traj_.global_traj.traj.getVel(t - traj_.global_traj.global_start_time);
		}
	}

	bool plannerManager::reboundReplan(const Eigen::Vector3d &start_pt,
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
		// cout.precision(3);
		// cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() 
		// 	 << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose() << endl;
		
		// if ((start_pt - local_target_pt).norm() < 0.2)
		//   	cout << "Close to goal" << endl;

		/*** STEP 1: INIT ***/
		ploy_traj_opt_->setIfTouchGoal(touch_goal);
		double ts = config_.polyTraj_piece_length / config_.max_vel * 2;

		poly_traj::MinJerkOpt initMJO;
		if (!computeInitState(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
							flag_polyInit, flag_randomPolyTraj, ts, initMJO))
		{
			return false;
		}

		// getInitConstraintPoints 调用了两次需要优化
		Eigen::MatrixXd cstr_pts = initMJO.getInitConstraintPoints(config_.constraint_points_perPiece);
		vector<std::pair<int, int>> segments;
		if (ploy_traj_opt_->finelyCheckAndSetConstraintPoints(segments, initMJO, true) == PolyTrajOptimizer::CHK_RET::ERR)
		{
			cout << "finelyCheckAndSetConstraintPoints" << endl;
			return false;
		}

		cout << "size segments:" << segments.size() << endl;

		t_init = ros::Time::now() - t_start;

		std::vector<Eigen::Vector3d> point_set;
		for (int i = 0; i < cstr_pts.cols(); ++i)
		point_set.push_back(cstr_pts.col(i));
		visualization_->displayInitPathList(point_set, 0.2, 0);

		t_start = ros::Time::now();

		// /*** STEP 2: OPTIMIZE ***/
		bool flag_success = false;
		vector<vector<Eigen::Vector3d>> vis_trajs;
		poly_traj::MinJerkOpt best_MJO;
		poly_traj::Trajectory initTraj = initMJO.getTraj();
		int PN = initTraj.getPieceNum();
		Eigen::MatrixXd all_pos = initTraj.getPositions();
		Eigen::MatrixXd innerPts = all_pos.block(0, 1, 3, PN - 1);
		Eigen::Matrix<double, 3, 3> headState, tailState;
		headState << initTraj.getJuncPos(0), initTraj.getJuncVel(0), initTraj.getJuncAcc(0);
		tailState << initTraj.getJuncPos(PN), initTraj.getJuncVel(PN), initTraj.getJuncAcc(PN);
		double final_cost;
		flag_success = ploy_traj_opt_->optimizeTrajectory(headState, tailState,
														  innerPts, initTraj.getDurations(), final_cost);
		best_MJO = ploy_traj_opt_->getMinJerkOpt();

		t_opt = ros::Time::now() - t_start;

		/*** STEP 3: Store and display results ***/
		cout << "Success=" << (flag_success ? "yes" : "no") << endl;
		if (flag_success)
		{
			static double sum_time = 0;
			static int count_success = 0;
			sum_time += (t_init + t_opt).toSec();
			count_success++;
			printf("Time:\033[42m%.3fms,\033[0m init:%.3fms, optimize:%.3fms, avg=%.3fms\n",
					(t_init + t_opt).toSec() * 1000, t_init.toSec() * 1000, t_opt.toSec() * 1000, sum_time / count_success * 1000);
			// cout << "total time:\033[42m" << (t_init + t_opt).toSec()
			//      << "\033[0m,init:" << t_init.toSec()
			//      << ",optimize:" << t_opt.toSec()
			//      << ",avg_time=" << sum_time / count_success << endl;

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

	bool plannerManager::computeInitState(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, 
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

	bool plannerManager::setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal)
	{
		poly_traj::Trajectory traj = opt.getTraj();
		Eigen::MatrixXd cps = opt.getInitConstraintPoints(config_.constraint_points_perPiece);
		ego_planner::PtsChk_t pts_to_check;
		bool ret = ploy_traj_opt_->computePointsToCheck(traj, ConstraintPoints::two_thirds_id(cps, touch_goal), pts_to_check);
		if (ret && pts_to_check.size() >= 1 && pts_to_check.back().size() >= 1)
		{
			traj_.setLocalTraj(traj, pts_to_check, ros::Time::now().toSec());
		}

		return ret;
	}
}
