#ifndef _PLAN_CONTAINER_H_
#define _PLAN_CONTAINER_H_

#include <Eigen/Eigen>
#include <vector>
#include <ros/ros.h>
#include <memory>

#include <optimizer/poly_traj_utils.hpp>

namespace DEVPlanner
{
typedef std::vector<std::vector<std::pair<double, Eigen::Vector3d>>> PtsChk_t;

struct GlobalTrajData
{
	poly_traj::Trajectory traj;
	double global_start_time; // world time
	double duration;

	/* Global traj time. 
		The corresponding global trajectory time of the current local target.
		Used in local target selection process */
	double glb_t_of_lc_tgt;
	/* Global traj time. 
		The corresponding global trajectory time of the last local target.
		Used in initial-path-from-last-optimal-trajectory generation process */
	double last_glb_t_of_lc_tgt;
};

struct LocalTrajData
{
	poly_traj::Trajectory traj;
	PtsChk_t pts_chk;
	int drone_id; // A negative value indicates no received trajectories.
	int traj_id;
	double duration;
	double start_time; // world time
	double end_time;   // world time
	Eigen::Vector3d start_pos;
	double des_clearance;
};

class TrajContainer
{
public:	
	GlobalTrajData global_traj;
	LocalTrajData local_traj;

	typedef std::shared_ptr<TrajContainer> Ptr;

	TrajContainer()
	{
		local_traj.traj_id = 0;
	}
	~TrajContainer() {}
};

}
#endif