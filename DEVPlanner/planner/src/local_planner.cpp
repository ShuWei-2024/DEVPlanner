#include "planner/planner_manager.h"

namespace DEVPlanner
{
    LocalPlanner::LocalPlanner(Config& conf, TrajContainer& traj)
    :config_(conf),
     traj_(traj)
    {
        
    }

    LocalPlanner::~LocalPlanner()
    {

    }

    void LocalPlanner::setLocalTraj(const poly_traj::Trajectory &trajectory, const PtsChk_t &pts_to_chk, const double &world_time, const int drone_id)
	{
		traj_.local_traj.drone_id = drone_id;
		if(traj_.local_traj.traj_id == INT_MAX)
			traj_.local_traj.traj_id = 0;
		traj_.local_traj.traj_id++;
		traj_.local_traj.duration = trajectory.getTotalDuration();
		traj_.local_traj.start_pos = trajectory.getJuncPos(0);
		traj_.local_traj.start_time = world_time;
		traj_.local_traj.traj = trajectory;
		traj_.local_traj.pts_chk = pts_to_chk;
	}

    void LocalPlanner::reset()
    {
        traj_.local_traj.drone_id = -1;
		traj_.local_traj.duration = 0.0;
		traj_.local_traj.traj_id = 0;
    }

// -----------------------------------------HorizenSearchLocalPlanner--------------------------------

    HorizenSearchLocalPlanner::HorizenSearchLocalPlanner(Config& conf, TrajContainer& traj)
    : LocalPlanner(conf, traj)
    {

    }

    void HorizenSearchLocalPlanner::getNextLocalTarget(const double planning_horizen,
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

} // namespace DEVPlanner