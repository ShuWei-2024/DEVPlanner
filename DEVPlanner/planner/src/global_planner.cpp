#include "planner/planner_manager.h"

namespace DEVPlanner
{
    GlobalPlanner::GlobalPlanner(Config& conf, TrajContainer& traj, const LocalPlanner::Ptr& local_planner)
    : config_(conf),
      traj_(traj)
    {
        local_planner_ = local_planner;
    }

    GlobalPlanner::~GlobalPlanner()
    {

    }

    void GlobalPlanner::setGlobalTraj(const poly_traj::Trajectory &trajectory, const double &world_time)
	{
		traj_.global_traj.traj = trajectory;
		traj_.global_traj.duration = trajectory.getTotalDuration();
		traj_.global_traj.global_start_time = world_time;
		traj_.global_traj.glb_t_of_lc_tgt = world_time;
		traj_.global_traj.last_glb_t_of_lc_tgt = -1.0;

        local_planner_->reset();
	}

// -----------------------------------------MinJerkGlobalPlanner---------------------------------------------
    MinJerkGlobalPlanner::MinJerkGlobalPlanner(Config& conf, TrajContainer& traj, const LocalPlanner::Ptr& local_planner)
    : GlobalPlanner(conf, traj, local_planner)
    {

    }

    bool MinJerkGlobalPlanner::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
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

			// 期望速度太大不满足速度限制
			des_vel /= 1.5;
		}

		auto time_now = ros::Time::now();
		setGlobalTraj(globalMJO.getTraj(), time_now.toSec());

		return true;
	}
}