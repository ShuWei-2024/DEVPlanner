#include "optimizer/poly_traj_opt.hpp"

#define DEBUG_OUTPUT false

#if DEBUG_OUTPUT
#define PRINTF_COND(STR, ...) printf(STR, __VA_ARGS__)
#else
#define PRINTF_COND(STR, ...)
#endif

namespace DEVPlanner 
{
    void PolyTrajOptimizer::setEnvironment(const mapManager::dynamicMap::Ptr& map)
    {
        map_ = map;

        a_star_.reset(new AStar);
        a_star_->initGridMap(map_, Eigen::Vector3i(100, 100, 100));

        flatmap.reset(config_.vehicle_mass, config_.grav_acc, config_.horiz_drag,
                      config_.vert_drag, config_.paras_drag, config_.speed_eps);
    }

    void PolyTrajOptimizer::delete_map()
    {
        map_.reset();
        a_star_->delete_map();
    }

    /* check collision and set {p,v} pairs to constrain points */
    PolyTrajOptimizer::CHK_RET PolyTrajOptimizer::finelyCheckAndSetConstraintPoints(std::vector<std::pair<int, int>> &segments,
                                                                                    const poly_traj::MinJerkOpt &pt_data,
                                                                                    const bool flag_first_init /*= true*/)
    {
        Eigen::MatrixXd init_points = pt_data.getInitConstraintPoints(config_.constraint_points_perPiece);
        poly_traj::Trajectory traj = pt_data.getTraj();

        if (flag_first_init)
        {
            cps_.resize_cp(init_points.cols());
            cps_.points = init_points;
        }

        /*** Segment the initial trajectory according to obstacles ***/
        vector<std::pair<int, int>> segment_ids; // 用于标记轨迹穿入和穿出障碍物的点
        constexpr int ENOUGH_INTERVAL = 2;
        int in_id = -1, out_id = -1;
        int same_occ_state_times = ENOUGH_INTERVAL + 1;
        bool occ, last_occ = false;
        bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
        int i_end = ConstraintPoints::two_thirds_id(init_points, touch_goal_); // only check closed 2/3 points.

        PtsChk_t pts_check;
        if (!computePointsToCheck(traj, i_end, pts_check)) // 在分段点间采样检查点
        {
            return CHK_RET::ERR;
        }

        for (int i = 0; i < i_end; ++i)
        {
            for (size_t j = 0; j < pts_check[i].size(); ++j)
            {
                occ = map_->isInflatedOccupied(pts_check[i][j].second);

                if (occ && !last_occ) // 表示轨迹进入障碍物的点
                {
                    if (same_occ_state_times > ENOUGH_INTERVAL || i == 0)
                    {
                        in_id = i;
                        flag_got_start = true;
                    }
                    same_occ_state_times = 0;
                    flag_got_end_maybe = false; // terminate in advance
                }
                else if (!occ && last_occ) // 表示轨迹穿出障碍物的点
                {
                    out_id = i + 1;
                    flag_got_end_maybe = true;
                    same_occ_state_times = 0;
                }
                else // 标记有连续多少次检查一直是不在障碍物或者一直在障碍物里
                {
                    ++same_occ_state_times;
                }

                // 表示穿出了障碍物且保持了一段时间无障碍则确定已经穿出障碍
                if (flag_got_end_maybe && (same_occ_state_times > ENOUGH_INTERVAL || (i == i_end - 1)))
                {
                    flag_got_end_maybe = false;
                    flag_got_end = true;
                }

                last_occ = occ;

                if (flag_got_start && flag_got_end)
                {
                    flag_got_start = false;
                    flag_got_end = false;
                    if (in_id < 0 || out_id < 0)
                    {
                        ROS_ERROR("Should not happen! in_id=%d, out_id=%d", in_id, out_id);
                        return CHK_RET::ERR;
                    }
                    segment_ids.push_back(std::pair<int, int>(in_id, out_id));
                }
            }
        }

        /* Collision free and return in advance */
        if (segment_ids.size() == 0)
        {
            return CHK_RET::OBS_FREE;
        }

        /*** a star search ***/
        vector<vector<Eigen::Vector3d>> a_star_pathes;
        for (size_t i = 0; i < segment_ids.size(); ++i)
        {
            // Search from back to head
            Eigen::Vector3d in(init_points.col(segment_ids[i].second)), out(init_points.col(segment_ids[i].first));
            ASTAR_RET ret = a_star_->AstarSearch(map_->getRes(), in, out);
            if (ret == ASTAR_RET::ASTAR_SUCCESS)
            {
                a_star_pathes.push_back(a_star_->getPath());
            }
            else if (ret == ASTAR_RET::SEARCH_ERR && i + 1 < segment_ids.size()) // connect the next segment
            {
                segment_ids[i].second = segment_ids[i + 1].second;
                segment_ids.erase(segment_ids.begin() + i + 1);
                --i;
                ROS_WARN("A corner case 2, I have never exeam it.");
            }
            else
            {
                ROS_WARN_COND(DEBUG_OUTPUT, "A-star error, force return!");
                return CHK_RET::ERR;
            }
        }

        /*** calculate bounds ***/
        int id_low_bound, id_up_bound;
        vector<std::pair<int, int>> bounds(segment_ids.size());
        for (size_t i = 0; i < segment_ids.size(); i++)
        {
            if (i == 0) // first segment
            {
                id_low_bound = 1;
                if (segment_ids.size() > 1)
                {
                    id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) / 2); // id_up_bound : -1.0f fix()
                }
                else
                {
                    id_up_bound = init_points.cols() - 2;
                }
            }
            else if (i == segment_ids.size() - 1) // last segment, i != 0 here
            {
                id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
                id_up_bound = init_points.cols() - 2;
            }
            else
            {
                id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
                id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) / 2);  // id_up_bound : -1.0f fix()
            }

            bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
        }

        /*** Adjust segment length ***/
        vector<std::pair<int, int>> adjusted_segment_ids(segment_ids.size());
        constexpr double MINIMUM_PERCENT = 0.0; // Each segment is guaranteed to have sufficient points to generate sufficient force
        int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
        for (size_t i = 0; i < segment_ids.size(); i++)
        {
            /*** Adjust segment length ***/
            num_points = segment_ids[i].second - segment_ids[i].first + 1;
            if (num_points < minimum_points)
            {
                double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

                adjusted_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first
                                                    ? segment_ids[i].first - add_points_each_side
                                                    : bounds[i].first;

                adjusted_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second
                                                    ? segment_ids[i].second + add_points_each_side
                                                    : bounds[i].second;
            }
            else
            {
                adjusted_segment_ids[i].first = segment_ids[i].first;
                adjusted_segment_ids[i].second = segment_ids[i].second;
            }
        }

        for (size_t i = 1; i < adjusted_segment_ids.size(); i++) // Avoid overlap
        {
            if (adjusted_segment_ids[i - 1].second >= adjusted_segment_ids[i].first)
            {
                double middle = (double)(adjusted_segment_ids[i - 1].second + adjusted_segment_ids[i].first) / 2.0;
                adjusted_segment_ids[i - 1].second = static_cast<int>(middle - 0.1);
                adjusted_segment_ids[i].first = static_cast<int>(middle + 1.1);
            }
        }

        // Used for return
        vector<std::pair<int, int>> final_segment_ids;

        /*** Assign data to each segment ***/
        for (size_t i = 0; i < segment_ids.size(); i++)
        {
            // step 1
            for (int j = adjusted_segment_ids[i].first; j <= adjusted_segment_ids[i].second; ++j)
                cps_.flag_temp[j] = false;

            // step 2
            int got_intersection_id = -1;
            for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
            {
                Eigen::Vector3d ctrl_pts_law(init_points.col(j + 1) - init_points.col(j - 1)), intersection_point;
                int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
                double val = (a_star_pathes[i][Astar_id] - init_points.col(j)).dot(ctrl_pts_law), init_val = val;
                while (true)
                {
                    last_Astar_id = Astar_id;

                    if (val >= 0)
                    {
                        ++Astar_id; // Previous Astar search from back to head
                        if (Astar_id >= (int)a_star_pathes[i].size())
                        {
                            break;
                        }
                    }
                    else
                    {
                        --Astar_id;
                        if (Astar_id < 0)
                        {
                            break;
                        }
                    }

                    val = (a_star_pathes[i][Astar_id] - init_points.col(j)).dot(ctrl_pts_law);

                    // val * init_val <= 0 跨过了90度的点
                    if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
                    {
                        intersection_point =
                            a_star_pathes[i][Astar_id] +
                            ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                            (ctrl_pts_law.dot(init_points.col(j) - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                            );

                        got_intersection_id = j;
                        break;
                    }
                }

                if (got_intersection_id >= 0)
                {
                    double length = (intersection_point - init_points.col(j)).norm();
                    if (length > 1e-5)
                    {
                        cps_.flag_temp[j] = true;
                        for (double a = length; a >= 0.0; a -= map_->getRes())
                        {
                            Eigen::Vector3d t_p = (a / length) * intersection_point + (1 - a / length) * init_points.col(j);
                            bool occ = map_->isInflatedOccupied(t_p);

                            if (occ || a < map_->getRes())
                            {
                                if (occ)
                                a += map_->getRes();
                                cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * init_points.col(j));
                                cps_.direction[j].push_back((intersection_point - init_points.col(j)).normalized());
                                break;
                            }
                        }
                    }
                    else
                    {
                        got_intersection_id = -1;
                    }
                }
            }

            /* Corner case: the segment length is too short. Here the control points may outside the A* path, leading to opposite gradient direction. So I have to take special care of it */
            if (segment_ids[i].second - segment_ids[i].first == 1)
            {
                Eigen::Vector3d ctrl_pts_law(init_points.col(segment_ids[i].second) - init_points.col(segment_ids[i].first)), intersection_point;
                Eigen::Vector3d middle_point = (init_points.col(segment_ids[i].second) + init_points.col(segment_ids[i].first)) / 2;
                int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
                double val = (a_star_pathes[i][Astar_id] - middle_point).dot(ctrl_pts_law), init_val = val;
                while (true)
                {
                    last_Astar_id = Astar_id;

                    if (val >= 0)
                    {
                        ++Astar_id; // Previous Astar search from back to head
                        if (Astar_id >= (int)a_star_pathes[i].size())
                        {
                            break;
                        }
                    }
                    else
                    {
                        --Astar_id;
                        if (Astar_id < 0)
                        {
                            break;
                        }
                    }

                    val = (a_star_pathes[i][Astar_id] - middle_point).dot(ctrl_pts_law);

                    if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
                    {
                        intersection_point =
                            a_star_pathes[i][Astar_id] +
                            ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                            (ctrl_pts_law.dot(middle_point - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                            );

                        if ((intersection_point - middle_point).norm() > 0.01) // 1cm.
                        {
                            cps_.flag_temp[segment_ids[i].first] = true;
                            cps_.base_point[segment_ids[i].first].push_back(init_points.col(segment_ids[i].first));
                            cps_.direction[segment_ids[i].first].push_back((intersection_point - middle_point).normalized());

                            got_intersection_id = segment_ids[i].first;
                        }
                        break;
                    }
                }
            }

            // step 3
            if (got_intersection_id >= 0)
            {
                for (int j = got_intersection_id + 1; j <= adjusted_segment_ids[i].second; ++j)
                if (!cps_.flag_temp[j])
                {
                    cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
                    cps_.direction[j].push_back(cps_.direction[j - 1].back());
                }

                for (int j = got_intersection_id - 1; j >= adjusted_segment_ids[i].first; --j)
                if (!cps_.flag_temp[j])
                {
                    cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
                    cps_.direction[j].push_back(cps_.direction[j + 1].back());
                }

                final_segment_ids.push_back(adjusted_segment_ids[i]);
            }
            else
            {
                // Just ignore, it does not matter ^_^.
                // ROS_ERROR("Failed to generate direction! segment_id=%d", i);
            }
        }

        segments = final_segment_ids;
        return CHK_RET::FINISH;
    }

	bool PolyTrajOptimizer::roughlyCheckConstraintPoints(void)
	{
		/*** Check and segment the initial trajectory according to obstacles ***/
		int in_id, out_id;
		vector<std::pair<int, int>> segment_ids;
		bool flag_new_obs_valid = false;
		int i_end = ConstraintPoints::two_thirds_id(cps_.points, touch_goal_); // only check closed 2/3 points.
		Eigen::Vector3d pos;
        
        for (int i = 1; i <= i_end; ++i)
		{ 
			pos = cps_.points.col(i);
			bool occ = map_->isInflatedOccupied(pos);

			/*** check if the new collision will be valid ***/
			if (occ)
			{
				for (size_t k = 0; k < cps_.direction[i].size(); ++k)
				{
					if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) < 1 * map_->getRes()) // current point is outside all the collision_points.
					{
						occ = false;
						break;
					}
				}
			}

			if (occ)
			{
				flag_new_obs_valid = true;

				int j;
				for (j = i - 1; j >= 0; --j)
				{
                    pos = cps_.points.col(j);
					occ = map_->isInflatedOccupied(pos);
					if (!occ)
					{
						in_id = j;
						break;
					}
				}
				if (j < 0) // fail to get the obs free point
				{
					ROS_ERROR("The drone is in obstacle. It means a crash in real-world.");
					in_id = 0;
				}

				for (j = i + 1; j < cps_.cp_size; ++j)
				{
                    pos = cps_.points.col(j);
					occ = map_->isInflatedOccupied(pos);

					if (!occ)
					{
						out_id = j;
						break;
					}
				}
				if (j >= cps_.cp_size) // fail to get the obs free point
				{
					ROS_WARN("Local target in collision, skip this planning.");

					force_stop_type_ = STOP_FOR_ERROR;
					return false;
				}

				i = j + 1;

				segment_ids.push_back(std::pair<int, int>(in_id, out_id));
			}
		}

		if (flag_new_obs_valid)
		{
			vector<vector<Eigen::Vector3d>> a_star_pathes;
			for (size_t i = 0; i < segment_ids.size(); ++i)
			{
				/*** a star search ***/
				Eigen::Vector3d in(cps_.points.col(segment_ids[i].second)), out(cps_.points.col(segment_ids[i].first));
				ASTAR_RET ret = a_star_->AstarSearch(/*(in-out).norm()/10+0.05*/ map_->getRes(), in, out);
				if (ret == ASTAR_RET::ASTAR_SUCCESS)
				{
					a_star_pathes.push_back(a_star_->getPath());
				}
				else if (ret == ASTAR_RET::SEARCH_ERR && i + 1 < segment_ids.size()) // connect the next segment
				{
					segment_ids[i].second = segment_ids[i + 1].second;
					segment_ids.erase(segment_ids.begin() + i + 1);
					--i;
					ROS_WARN("A corner case 2, I have never exeam it.");
				}
				else
				{
					ROS_ERROR_COND(DEBUG_OUTPUT, "A-star error");
					segment_ids.erase(segment_ids.begin() + i);
					--i;
				}
			}

			for (size_t i = 1; i < segment_ids.size(); i++) // Avoid overlap
			{
				if (segment_ids[i - 1].second >= segment_ids[i].first)
				{
					double middle = (double)(segment_ids[i - 1].second + segment_ids[i].first) / 2.0;
					segment_ids[i - 1].second = static_cast<int>(middle - 0.1);
					segment_ids[i].first = static_cast<int>(middle + 1.1);
				}
			}

			/*** Assign parameters to each segment ***/
			for (size_t i = 0; i < segment_ids.size(); ++i)
			{
				// step 1
				for (int j = segment_ids[i].first; j <= segment_ids[i].second; ++j)
				cps_.flag_temp[j] = false;

				// step 2
				int got_intersection_id = -1;
				for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
				{
					Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)), intersection_point;
					int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
					double val = (a_star_pathes[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law), init_val = val;
					while (true)
					{
						last_Astar_id = Astar_id;

						if (val >= 0)
						{
							++Astar_id; // Previous Astar search from back to head
							if (Astar_id >= (int)a_star_pathes[i].size())
							{
								break;
							}
						}
						else
						{
							--Astar_id;
							if (Astar_id < 0)
							{
								break;
							}
						}

						val = (a_star_pathes[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

						if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
						{
							intersection_point =
								a_star_pathes[i][Astar_id] +
								((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
								(ctrl_pts_law.dot(cps_.points.col(j) - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
								);

							got_intersection_id = j;
							break;
						}
					}

					if (got_intersection_id >= 0)
					{
						double length = (intersection_point - cps_.points.col(j)).norm();
						if (length > 1e-5)
						{
							cps_.flag_temp[j] = true;
							for (double a = length; a >= 0.0; a -= map_->getRes())
							{
                                pos = (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
								bool occ = map_->isInflatedOccupied(pos);

								if (occ || a < map_->getRes())
								{
									if (occ)
										a += map_->getRes();
									cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));
									cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
									break;
								}
							}
						}
						else
						{
							got_intersection_id = -1;
						}
					}
				}

				//step 3
				if (got_intersection_id >= 0)
				{
					for (int j = got_intersection_id + 1; j <= segment_ids[i].second; ++j)
						if (!cps_.flag_temp[j])
						{
							cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
							cps_.direction[j].push_back(cps_.direction[j - 1].back());
						}

					for (int j = got_intersection_id - 1; j >= segment_ids[i].first; --j)
						if (!cps_.flag_temp[j])
						{
							cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
							cps_.direction[j].push_back(cps_.direction[j + 1].back());
						}
				}
				else
					ROS_WARN_COND(DEBUG_OUTPUT, "Failed to generate direction. It doesn't matter.");
			}

			force_stop_type_ = STOP_FOR_REBOUND;
			return true;
		}

		return false;
	}

    bool PolyTrajOptimizer::computePointsToCheck(poly_traj::Trajectory &traj,
                                                 int id_cps_end,
                                                 PtsChk_t &pts_check)
    {
        // id_cps_end 要检查的小段分段点个数
        pts_check.clear();
        pts_check.resize(id_cps_end);
        // RES 每个栅格多少米
        const double RES = map_->getRes(), RES_2 = RES / 2;
        Eigen::VectorXd durations = traj.getDurations();
        Eigen::VectorXd t_seg_start(durations.size() + 1);
        t_seg_start(0) = 0;
        for (int i = 0; i < durations.size(); ++i)
        t_seg_start(i + 1) = t_seg_start(i) + durations(i); // 每段轨迹的开始时间
        const double DURATION = durations.sum(); // 总时间
        double t = 0.0, t_step = min(RES / config_.max_vel, durations.minCoeff() / max(config_.constraint_points_perPiece, 1) / 1.5);
        Eigen::Vector3d pt_last = traj.getPos(0.0);
        // pts_check[0].push_back(pt_last);
        int id_cps_curr = 0, id_piece_curr = 0;

        while (true)
        {
            if (t > DURATION)
            {
                if (touch_goal_ && pts_check.size() > 0)
                {
                    while (pts_check.back().size() == 0)
                    {
                        pts_check.pop_back();
                    }

                    if (pts_check.size() <= 0)
                    {
                        ROS_ERROR("Failed to get points list to check (0x02). pts_check.size()=%d", (int)pts_check.size());
                        return false;
                    }
                    else
                    {
                        return true;
                    }
                }
                else
                {
                    ROS_ERROR("Failed to get points list to check (0x01). touch_goal_=%d, pts_check.size()=%d", touch_goal_, (int)pts_check.size());
                    pts_check.clear();
                    return false;
                }
            }

            // 每条轨迹分 N 个大段，每个大段分 constraint_points_perPiece 个小段
            // id_piece_curr: 当前在哪个大段的轨迹
            // constraint_points_perPiece: 每个大段轨迹有多少个小段轨迹
            // t_seg_start(id_piece_curr): 当前这个大段轨迹的起始时间
            // durations(id_piece_curr): 当前大段的持续时间
            // durations(id_piece_curr) / constraint_points_perPiece 当前大段中每个小段持续时间
            // next_t_stp: 当前小段的起始时间
            const double next_t_stp = t_seg_start(id_piece_curr) + durations(id_piece_curr) / config_.constraint_points_perPiece * ((id_cps_curr + 1) - config_.constraint_points_perPiece * id_piece_curr);
            if (t >= next_t_stp)
            {
                // 查看是否到达下一个大段
                if (id_cps_curr + 1 >= config_.constraint_points_perPiece * (id_piece_curr + 1))
                {
                    ++id_piece_curr;
                }
                // 判断是否已经获取到足够的点
                if (++id_cps_curr >= id_cps_end)
                {
                    break;
                }
            }

            // t < 1e-5 || pts_check[id_cps_curr].size() == 0 用于起始点判断
            // (pt - pt_last).cwiseAbs().maxCoeff() > RES_2  只有大于1/2栅格分辨率去更新才有意义
            // pts_check[id_cps_curr] 在t趋近于next_t_stp的过程中会被多次插入点，不断接近与小段分段点
            Eigen::Vector3d pt = traj.getPos(t);
            if (t < 1e-5 || pts_check[id_cps_curr].size() == 0 || (pt - pt_last).cwiseAbs().maxCoeff() > RES_2)
            {
                pts_check[id_cps_curr].emplace_back(std::pair<double, Eigen::Vector3d>(t, pt));
                pt_last = pt;
            }

            t += t_step;
        }

        return true;
    }

    bool PolyTrajOptimizer::optimizeTrajectory(const Eigen::MatrixXd &iniState, const Eigen::MatrixXd &finState,
                                               const Eigen::MatrixXd &initInnerPts, const Eigen::VectorXd &initT,
                                               double &final_cost)
    {
        if (initInnerPts.cols() != (initT.size() - 1))
        {
            ROS_ERROR("initInnerPts.cols() != (initT.size()-1)");
            return false;
        }

        // Preparision 1: Some mise params
        #if DEBUG_OUTPUT
            ros::Time t0 = ros::Time::now(), t1, t2;
        #endif
        int restart_nums = 0, rebound_times = 0;
        bool flag_force_return, flag_still_unsafe, flag_success;
        int last_result = 0;

        // Preparision 2: Trajectory related params
        t_now_ = ros::Time::now().toSec();
        piece_num_ = initT.size();
        jerkOpt_.reset(iniState, finState, piece_num_);
        // 保存内部点(PN-1)*3个double值，因为每个内部点是(x,y,z)三个值所以乘3，以及每段时间 PN个double值
        // 4 * (PN - 1) + 1 = 4*PN-3 = (PN-1)*3+PN 
        variable_num_ = 4 * (piece_num_ - 1) + 1;
        // 优化的变量
        double x_init[variable_num_];
        // 赋值内部点
        memcpy(x_init, initInnerPts.data(), initInnerPts.size() * sizeof(x_init[0]));
        // 内存映射
        Eigen::Map<Eigen::VectorXd> Vt(x_init + initInnerPts.size(), initT.size());
        RealT2VirtualT(initT, Vt);

        // Preparision 3: LBFGS related params
        lbfgs::lbfgs_parameter_t lbfgs_params;
        lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
        lbfgs_params.mem_size = 16;
        lbfgs_params.max_iterations = 200;
        lbfgs_params.min_step = 1e-32;
        // lbfgs_params.abs_curv_cond = 0;
        lbfgs_params.past = 3;
        lbfgs_params.delta = 1.0e-2;
        do
        {
            /* ---------- prepare ---------- */
            iter_num_ = 0;
            flag_force_return = false;
            force_stop_type_ = DONT_STOP;
            flag_still_unsafe = false;
            flag_success = false;

            /* ---------- optimize ---------- */
            #if DEBUG_OUTPUT
                t1 = ros::Time::now();
            #endif
            int result = lbfgs::lbfgs_optimize(
                variable_num_,
                x_init,
                &final_cost,
                PolyTrajOptimizer::costFunctionCallback,
                NULL,
                PolyTrajOptimizer::earlyExitCallback,
                this,
                &lbfgs_params);
            last_result = result;

            #if DEBUG_OUTPUT
                t2 = ros::Time::now();
                double time_ms = (t2 - t1).toSec() * 1000;
                double total_time_ms = (t2 - t0).toSec() * 1000;
            #endif

            /* ---------- get result and check collision ---------- */
            if (result == lbfgs::LBFGS_CONVERGENCE ||
                result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
                result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
                result == lbfgs::LBFGS_STOP)
            {
                flag_force_return = false;

                /* double check: fine collision check */
                std::vector<std::pair<int, int>> segments_nouse;
                if (finelyCheckAndSetConstraintPoints(segments_nouse, jerkOpt_, false) == CHK_RET::OBS_FREE)
                {
                    flag_success = true;
                    PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\n\033[0m", iter_num_, time_ms, total_time_ms, final_cost);
                }
                else
                {
                    // A not-blank return value means collision to obstales
                    flag_still_unsafe = true;
                    restart_nums++;
                    PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f, fine check collided, keep optimizing\n\033[0m", iter_num_, time_ms);
                }
            }
            else if (result == lbfgs::LBFGSERR_CANCELED)
            {
                flag_force_return = true;
                rebound_times++;
                PRINTF_COND("iter=%d, time(ms)=%f, rebound\n", iter_num_, time_ms);
            }
            else
            {
                PRINTF_COND("iter=%d, time(ms)=%f, error\n", iter_num_, time_ms);
                ROS_WARN_COND(DEBUG_OUTPUT, "Solver error. Return = %d, %s. Skip this planning.", result, lbfgs::lbfgs_strerror(result));
            }

        } while ((flag_still_unsafe && restart_nums < 3) ||
                (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

        if (!flag_success)
        {
            const char* stop_type = "DONT_STOP";
            if (force_stop_type_ == STOP_FOR_REBOUND)
                stop_type = "STOP_FOR_REBOUND";
            else if (force_stop_type_ == STOP_FOR_ERROR)
                stop_type = "STOP_FOR_ERROR";

            ROS_WARN("[PolyTrajOptimizer] optimize failed: lbfgs_result=%d(%s), final_cost=%.3f, "
                     "still_unsafe=%d, force_return=%d, stop_type=%s, restart_nums=%d, rebound_times=%d",
                     last_result, lbfgs::lbfgs_strerror(last_result), final_cost,
                     flag_still_unsafe, flag_force_return, stop_type, restart_nums, rebound_times);
        }

        return flag_success;
    }

    /* callbacks by the L-BFGS optimizer */
    double PolyTrajOptimizer::costFunctionCallback(void *func_data, const double *x, double *grad, const int n)
    {
        PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);

        Eigen::Map<const Eigen::MatrixXd> P(x, 3, opt->piece_num_ - 1);
        Eigen::Map<const Eigen::VectorXd> t(x + (3 * (opt->piece_num_ - 1)), opt->piece_num_);
        Eigen::Map<Eigen::MatrixXd> gradP(grad, 3, opt->piece_num_ - 1);
        Eigen::Map<Eigen::VectorXd> gradt(grad + (3 * (opt->piece_num_ - 1)), opt->piece_num_);
        
        Eigen::VectorXd T(opt->piece_num_);
        Eigen::VectorXd gradT(opt->piece_num_);
        
        double smoo_cost = 0, time_cost = 0;
        double integral_cost = 0;

        opt->VirtualT2RealT(t, T); // Unbounded virtual time to real time

        opt->jerkOpt_.generate(P, T); // Generate trajectory from {P,T}

		opt->jerkOpt_.initGradCost(gradT, smoo_cost);

        double SmoothingEps = 1.0e-2;
        
        opt->attachPenaltyFunctional(T, opt->jerkOpt_.get_b(), SmoothingEps,
                                     opt->flatmap, integral_cost, gradT);

        if (opt->allowRebound())
        {
            opt->roughlyCheckConstraintPoints(); // Trajectory rebound
        }

        opt->jerkOpt_.getGrad2TP(gradT, gradP); // Gradient prepagation

        opt->VirtualTGradCost(T, t, gradT, gradt, time_cost); // Real time back to virtual time

        opt->iter_num_ += 1;
        
        return smoo_cost + integral_cost + time_cost;
    }

    int PolyTrajOptimizer::earlyExitCallback(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls)
    {
        PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);

        return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
    }

     /* mappings between real world time and unconstrained virtual time */
    template <typename EIGENVEC>
    void PolyTrajOptimizer::RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT)
    {
        for (int i = 0; i < RT.size(); ++i)
        {
            VT(i) = RT(i) > 1.0 ? (sqrt(2.0 * RT(i) - 1.0) - 1.0)
                                : (1.0 - sqrt(2.0 / RT(i) - 1.0));
        }
    }

    template <typename EIGENVEC>
    void PolyTrajOptimizer::VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT)
    {
        for (int i = 0; i < VT.size(); ++i)
        {
            RT(i) = VT(i) > 0.0 ? ((0.5 * VT(i) + 1.0) * VT(i) + 1.0)
                                : 1.0 / ((0.5 * VT(i) - 1.0) * VT(i) + 1.0);
        }
    }

    template <typename EIGENVEC, typename EIGENVECGD>
    void PolyTrajOptimizer::VirtualTGradCost(const Eigen::VectorXd &RT, const EIGENVEC &VT,
                                             const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
                                             double &costT)
    {
        for (int i = 0; i < VT.size(); ++i)
        {
            double gdVT2Rt;
            if (VT(i) > 0)
            {
                gdVT2Rt = VT(i) + 1.0;
            }
            else
            {
                double denSqrt = (0.5 * VT(i) - 1.0) * VT(i) + 1.0;
                gdVT2Rt = (1.0 - VT(i)) / (denSqrt * denSqrt);
            }

            gdVT(i) = (gdRT(i) + config_.wei_time) * gdVT2Rt;
        }

        costT = RT.sum() * config_.wei_time;
    }

    static inline bool smoothedL1(const double &x,
                                      const double &mu,
                                      double &f,
                                      double &df)
    {
        if (x < 0.0)
        {
            return false;
        }
        else if (x > mu)
        {
            f = x - 0.5 * mu;
            df = 1.0;
            return true;
        }
        else
        {
            const double xdmu = x / mu;
            const double sqrxdmu = xdmu * xdmu;
            const double mumxd2 = mu - 0.5 * x;
            f = mumxd2 * sqrxdmu * xdmu;
            df = sqrxdmu * ((-0.5) * xdmu + 3.0 * mumxd2 / mu);
            return true;
        }
    }

    void PolyTrajOptimizer::attachPenaltyFunctional(const Eigen::VectorXd &T,
                                                    const Eigen::MatrixX3d &coeffs,
                                                    const double &smoothFactor,
                                                    flatness::FlatnessMap &flatMap,
                                                    double &cost,
                                                    Eigen::VectorXd &gradT)
    {
        const double velSqrMax = config_.max_vel * config_.max_vel;
        const double omgSqrMax = config_.max_omg * config_.max_omg;
        const double thetaMax = config_.max_tilt_angle;
        const double thrustMean = 0.5 * (config_.max_thrust + config_.min_thrust);
        const double thrustRadi = 0.5 * fabs(config_.max_thrust - config_.min_thrust);
        const double thrustSqrRadi = thrustRadi * thrustRadi;

        const double weightPos = config_.weight_pos;
        const double weightVel = config_.weight_vel;
        const double weightOmg = config_.weight_omg;
        const double weightTheta = config_.weight_theta;
        const double weightThrust = config_.weight_thrust;

        const int integralResolution = config_.constraint_points_perPiece;

        Eigen::Vector3d pos, vel, acc, jer, sna;
        Eigen::Vector3d totalGradPos, totalGradVel, totalGradAcc, totalGradJer;
        double totalGradPsi, totalGradPsiD;
        double thr, cos_theta;
        Eigen::Vector4d quat;
        Eigen::Vector3d omg;
        double gradThr;
        Eigen::Vector4d gradQuat;
        Eigen::Vector3d gradPos, gradVel, gradOmg;

        double step, alpha;
        double s1, s2, s3, s4, s5;
        Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
        Eigen::Vector3d outerNormal;
        double violaPos, violaVel, violaOmg, violaTheta, violaThrust;
        double violaPosPenaD, violaVelPenaD, violaOmgPenaD, violaThetaPenaD, violaThrustPenaD;
        double violaPosPena, violaVelPena, violaOmgPena, violaThetaPena, violaThrustPena;
        double node, pena;
        int i_dp = 0;

        const int pieceNum = T.size();
        const double integralFrac = 1.0 / integralResolution;
        for (int i = 0; i < pieceNum; i++)
        {
            const Eigen::Matrix<double, 6, 3> &c = coeffs.block<6, 3>(i * 6, 0);
            step = T(i) * integralFrac;
            for (int j = 0; j <= integralResolution; j++)
            {
                s1 = j * step;
                s2 = s1 * s1;
                s3 = s2 * s1;
                s4 = s2 * s2;
                s5 = s4 * s1;
                beta0(0) = 1.0, beta0(1) = s1, beta0(2) = s2, beta0(3) = s3, beta0(4) = s4, beta0(5) = s5;
                beta1(0) = 0.0, beta1(1) = 1.0, beta1(2) = 2.0 * s1, beta1(3) = 3.0 * s2, beta1(4) = 4.0 * s3, beta1(5) = 5.0 * s4;
                beta2(0) = 0.0, beta2(1) = 0.0, beta2(2) = 2.0, beta2(3) = 6.0 * s1, beta2(4) = 12.0 * s2, beta2(5) = 20.0 * s3;
                beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0, beta3(4) = 24.0 * s1, beta3(5) = 60.0 * s2;
                beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0, beta4(5) = 120.0 * s1;
                pos = c.transpose() * beta0;
                vel = c.transpose() * beta1;
                acc = c.transpose() * beta2;
                jer = c.transpose() * beta3;
                sna = c.transpose() * beta4;

                flatMap.forward(vel, acc, jer, 0.0, 0.0, thr, quat, omg);

                violaVel = vel.squaredNorm() - velSqrMax;
                violaOmg = omg.squaredNorm() - omgSqrMax;
                cos_theta = 1.0 - 2.0 * (quat(1) * quat(1) + quat(2) * quat(2));
                violaTheta = acos(cos_theta) - thetaMax;
                violaThrust = (thr - thrustMean) * (thr - thrustMean) - thrustSqrRadi;

                gradThr = 0.0;
                gradQuat.setZero();
                gradPos.setZero(), gradVel.setZero(), gradOmg.setZero();
                pena = 0.0;
                
                cps_.points.col(i_dp) = pos;

                // collision
                if (obstacleGradCostPos(i_dp, pos, gradPos, violaPos))
                {
                    if(smoothedL1(violaPos, smoothFactor, violaPosPena, violaPosPenaD))
                    {
                        gradPos *= weightPos * violaPosPenaD;
                        pena += weightPos * violaPosPena;
                    }
                }

                if (j != integralResolution || (j == integralResolution && i == pieceNum - 1))
                {
                    ++i_dp;
                }

                if (smoothedL1(violaVel, smoothFactor, violaVelPena, violaVelPenaD))
                {
                    gradVel += weightVel * violaVelPenaD * 2.0 * vel;
                    pena += weightVel * violaVelPena;
                }

                if (smoothedL1(violaOmg, smoothFactor, violaOmgPena, violaOmgPenaD))
                {
                    gradOmg += weightOmg * violaOmgPenaD * 2.0 * omg;
                    pena += weightOmg * violaOmgPena;
                }

                if (smoothedL1(violaTheta, smoothFactor, violaThetaPena, violaThetaPenaD))
                {
                    gradQuat += weightTheta * violaThetaPenaD /
                                sqrt(1.0 - cos_theta * cos_theta) * 4.0 *
                                Eigen::Vector4d(0.0, quat(1), quat(2), 0.0);
                    pena += weightTheta * violaThetaPena;
                }

                if (smoothedL1(violaThrust, smoothFactor, violaThrustPena, violaThrustPenaD))
                {
                    gradThr += weightThrust * violaThrustPenaD * 2.0 * (thr - thrustMean);
                    pena += weightThrust * violaThrustPena;
                }

                flatMap.backward(gradPos, gradVel, gradThr, gradQuat, gradOmg,
                                    totalGradPos, totalGradVel, totalGradAcc, totalGradJer,
                                    totalGradPsi, totalGradPsiD);

                node = (j == 0 || j == integralResolution) ? 0.5 : 1.0;
                alpha = j * integralFrac;
                jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += (beta0 * totalGradPos.transpose() +
                                                            beta1 * totalGradVel.transpose() +
                                                            beta2 * totalGradAcc.transpose() +
                                                            beta3 * totalGradJer.transpose()) *
                                                            node * step;
                gradT(i) += (totalGradPos.dot(vel) +
                                totalGradVel.dot(acc) +
                                totalGradAcc.dot(jer) +
                                totalGradJer.dot(sna)) *
                                alpha * node * step +
                            node * integralFrac * pena;
                cost += node * step * pena;
            }
        }

        return;
    }

	bool PolyTrajOptimizer::allowRebound(void)
	{
		// criterion 1
		if (iter_num_ < 3)
			return false;

		// criterion 2
		double min_product = 1;
		for (int i = 3; i <= cps_.points.cols() - 4; ++i) // ignore head and tail
		{
			double product = ((cps_.points.col(i) - cps_.points.col(i - 1)).normalized()).dot((cps_.points.col(i + 1) - cps_.points.col(i)).normalized());
			if (product < min_product)
			{
				min_product = product;
			}
		}
		if (min_product < 0.87) // 30 degree
			return false;

		// all the criterion passed
		return true;
	}

    bool PolyTrajOptimizer::obstacleGradCostPos(const int i_dp,
                                              const Eigen::Vector3d &p,
                                              Eigen::Vector3d &gradp,
                                              double &costp)
    {
        if (i_dp == 0 || i_dp > ConstraintPoints::two_thirds_id(cps_.points, touch_goal_)) // only apply to first 2/3
            return false;

        gradp.setZero();
        costp = 0;

        // Obatacle cost
        for (size_t j = 0; j < cps_.direction[i_dp].size(); ++j)
        {
            Eigen::Vector3d ray = (p - cps_.base_point[i_dp][j]);
            double dist = ray.dot(cps_.direction[i_dp][j]);
            double dist_err = config_.obs_clearance - dist;
            Eigen::Vector3d dist_grad = cps_.direction[i_dp][j];

            costp += config_.wei_obs * pow(dist_err, 3);
            gradp += -config_.wei_obs * 3.0 * dist_err * dist_err * dist_grad;
        }

        return true;
    }
} // namespace DEVPlanner
