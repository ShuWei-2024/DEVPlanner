#include <traj_tracker/traj_tracker.h>

using namespace Eigen;

namespace DEVPlanner
{
    TrajTracker::TrajTracker(ros::NodeHandle nh)
    : nh_(nh),
     heartbeat_time_(0),
     stateOdom(ft::Model::numState, 1),
     stateOdomPrevious(ft::Model::numState, 1),
     stateCmd(ft::Model::numState, 1),
     stateMpc(ft::Model::numState, 1)
    {
        getParam("time_forward", time_forward_, 1.0);
        getParam("flip_yaw_at_end", flip_yaw_at_end_, false);
        getParam("turn_yaw_to_center_at_end", turn_yaw_to_center_at_end_, false);
        getParam("yaw_dot_max_per_sec", yaw_dot_max_per_sec_, M_PI/2);
        getParam("yaw_dot_dot_max_per_sec", yaw_dot_dot_max_per_sec_, 3 * M_PI);
        getParam("position_cmd_topic", position_cmd_topic_, std::string("/position_cmd"));
        getParam("enable_mpc", enable_mpc, true);
        getParam("enable_debug", enable_debug, false);

        poly_traj_sub_ = nh_.subscribe("/ploy_traj_cmd", 10, &TrajTracker::poly_traj_callback, this);
        heartbeat_sub_ = nh_.subscribe("/heartbeat", 10, &TrajTracker::heartbeat_callback, this);
        sub_odom_ = nh_.subscribe("odom", 5, &TrajTracker::odom_callback, this, ros::TransportHints().tcpNoDelay());
        pos_cmd_pub_ = nh_.advertise<quadrotor_msgs::PositionCommand>(position_cmd_topic_, 50);
        theta_pub_ = nh_.advertise<visualization_msgs::Marker>("theta_debug", 1);
        predict_pub_ = nh_.advertise<nav_msgs::Path>("predict_path", 1);
        debug_pub_ = nh_.advertise<traj_tracker::posCtrlDebug>("pos_ctrl_debug", 1);

        cmd_timer_ = nh_.createTimer(ros::Duration(0.01), &TrajTracker::cmd_callback, this);

        if(enable_mpc)
        {
            getParam("horizon", horizon, 15);
            getParam("qVTheta", qVTheta, 0.15);
            getParam("dTheta", dTheta, 0.25);
            getParam("stateUpper", stateUpper, std::vector<double>{ 100,  3,  5,  100,  3,  5,  100,  3,  5,     100,   1.6,  20});
            getParam("stateLower", stateLower, std::vector<double>{-100, -3, -5, -100, -3, -5, -100, -3, -5,   0.001,  -0.1, -20});
            getParam("inputUpper", inputUpper, std::vector<double>{ 8,  8,  8,  15});
            getParam("inputLower", inputLower, std::vector<double>{-8, -8, -8, -15});

            mpc_solver.reset(new ft::MpcSolver(horizon, qVTheta, dTheta,
                                                stateUpper,
                                                stateLower,
                                                inputUpper,
                                                inputLower));
            timer_mpc_ = nh_.createTimer(ros::Duration(mpcT), &TrajTracker::mpc_callback, this);
        }

        last_yaw_ = 0.0;
        last_yawdot_ = 0.0;

        ROS_INFO("[Traj tracker]: ready.");
    }

    void TrajTracker::heartbeat_callback(std_msgs::EmptyPtr msg)
    {
        heartbeat_time_ = ros::Time::now();
    }

    void TrajTracker::poly_traj_callback(traj_utils::PolyTrajPtr msg)
    {
        if (msg->order != 5)
        {
            ROS_ERROR("[traj_server] Only support trajectory order equals 5 now!");
            return;
        }
        if (msg->duration.size() * (msg->order + 1) != msg->coef_x.size())
        {
            ROS_ERROR("[traj_server] WRONG trajectory parameters, ");
            return;
        }

        int piece_nums = msg->duration.size();
        std::vector<double> dura(piece_nums);
        std::vector<poly_traj::CoefficientMat> cMats(piece_nums);
        for (int i = 0; i < piece_nums; ++i)
        {
            int i6 = i * 6;
            cMats[i].row(0) << msg->coef_x[i6 + 0], msg->coef_x[i6 + 1], msg->coef_x[i6 + 2],
                msg->coef_x[i6 + 3], msg->coef_x[i6 + 4], msg->coef_x[i6 + 5];
            cMats[i].row(1) << msg->coef_y[i6 + 0], msg->coef_y[i6 + 1], msg->coef_y[i6 + 2],
                msg->coef_y[i6 + 3], msg->coef_y[i6 + 4], msg->coef_y[i6 + 5];
            cMats[i].row(2) << msg->coef_z[i6 + 0], msg->coef_z[i6 + 1], msg->coef_z[i6 + 2],
                msg->coef_z[i6 + 3], msg->coef_z[i6 + 4], msg->coef_z[i6 + 5];

            dura[i] = msg->duration[i];
        }

        std::lock_guard<std::mutex> lock(mpc_mutex);

        real_time = 0;
        state_predict_done = false;
        receive_traj_ = false;

        traj_.reset(new poly_traj::Trajectory(dura, cMats));

        start_time_ = msg->start_time;
        traj_duration_ = traj_->getTotalDuration();
        traj_id_ = msg->traj_id;
        
        if(enable_mpc)
        {
            traj_->samplePoints(0.001);
            mpc_solver->setTrajectory(traj_);
        }

        fail_times = 0;
        emergency_stop = false;
        receive_traj_ = true;
    }

    void TrajTracker::odom_callback(const nav_msgs::Odometry& odom)
    {
        std::lock_guard<std::mutex> lock(mpc_mutex);

        global_odom = odom;
        
        odomT = (odom.header.stamp - tOdom).toSec();
        tOdom = odom.header.stamp;
        
        pDrone << odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z;
        vDrone << odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z;
        aDrone << odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z;
        
        if(enable_mpc)
        {
            stateOdomPrevious = stateOdom;
            
            stateOdom.coeffRef(0, 0) = pDrone(0);
            stateOdom.coeffRef(3, 0) = pDrone(1);
            stateOdom.coeffRef(6, 0) = pDrone(2);
            stateOdom.coeffRef(1, 0) = vDrone(0);
            stateOdom.coeffRef(4, 0) = vDrone(1);
            stateOdom.coeffRef(7, 0) = vDrone(2);
            stateOdom.coeffRef(9, 0) = receive_traj_ ? traj_->findNearestTime(pDrone) : 0;
        }
    }

    std::pair<double, double> TrajTracker::calculate_yaw(double t_cur, Eigen::Vector3d &pos, double dt)
    {
        std::pair<double, double> yaw_yawdot(0, 0);

        // 计算轨迹从当前执行 time_forward_ 后相对于现在 pos 的方向（yaw）
        Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_
                                    ? traj_->getPos(t_cur + time_forward_) - pos
                                    : traj_->getPos(traj_duration_) - pos;
        double yaw_temp = dir.norm() > 0.1
                                ? atan2(dir(1), dir(0))
                                : last_yaw_;

        double yawdot = 0;
        double d_yaw = yaw_temp - last_yaw_;
        // 限制在 -PI ~ PI
        if (d_yaw >= M_PI)
        {
            d_yaw -= 2 * M_PI;
        }
        if (d_yaw <= -M_PI)
        {
            d_yaw += 2 * M_PI;
        }

        const double YDM = d_yaw >= 0 ? yaw_dot_max_per_sec_ : -yaw_dot_max_per_sec_;
        const double YDDM = d_yaw >= 0 ? yaw_dot_dot_max_per_sec_ : -yaw_dot_dot_max_per_sec_;
        double d_yaw_max;
        if (fabs(last_yawdot_ + dt * YDDM) <= fabs(YDM))
        {
            // yawdot = last_yawdot_ + dt * YDDM;
            d_yaw_max = last_yawdot_ * dt + 0.5 * YDDM * dt * dt;
        }
        else
        {
            // yawdot = YDM;
            double t1 = (YDM - last_yawdot_) / YDDM;
            d_yaw_max = ((dt - t1) + dt) * (YDM - last_yawdot_) / 2.0;
        }

        if (fabs(d_yaw) > fabs(d_yaw_max))
        {
            d_yaw = d_yaw_max;
        }
        yawdot = d_yaw / dt;

        double yaw = last_yaw_ + d_yaw;
        if (yaw > M_PI)
            yaw -= 2 * M_PI;
        if (yaw < -M_PI)
            yaw += 2 * M_PI;
        yaw_yawdot.first = yaw;
        yaw_yawdot.second = yawdot;

        last_yaw_ = yaw_yawdot.first;
        last_yawdot_ = yaw_yawdot.second;

        return yaw_yawdot;
    }

    void TrajTracker::publish_cmd(const Eigen::Vector3d& p, const Eigen::Vector3d& v, const Eigen::Vector3d& a, const Eigen::Vector3d& j, double y, double yd)
    {
        cmd_.header.stamp = ros::Time::now();
        cmd_.header.frame_id = "world";
        cmd_.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
        cmd_.trajectory_id = traj_id_;

        cmd_.position.x = p(0);
        cmd_.position.y = p(1);
        cmd_.position.z = p(2);
        cmd_.velocity.x = v(0);
        cmd_.velocity.y = v(1);
        cmd_.velocity.z = v(2);
        cmd_.acceleration.x = a(0);
        cmd_.acceleration.y = a(1);
        cmd_.acceleration.z = a(2);
        cmd_.jerk.x = j(0);
        cmd_.jerk.y = j(1);
        cmd_.jerk.z = j(2);
        cmd_.yaw = y;
        // cmd_.yaw = atan2(v(1),v(0));
        cmd_.yaw_dot = yd;
        pos_cmd_pub_.publish(cmd_);

        last_pos_ = p;
    }

    void TrajTracker::mpc_callback(const ros::TimerEvent& event)
    {
        if(!receive_traj_ || !enable_mpc) return;

        std::lock_guard<std::mutex> lock(mpc_mutex);
        
        tMpc = ros::Time::now();
        stateL = mpc_solver->statePredict.col(0);
        stateR = mpc_solver->statePredict.col(1);
        // calculate stateMPC
        stateMpc = (stateOdom - stateOdomPrevious) / odomT * (tMpc - tOdom).toSec() + stateOdom;

        // update some state from last horizon
        if (fail_times > 3)
        {
            stateMpc.coeffRef(2, 0) = 0;
            stateMpc.coeffRef(5, 0) = 0;
            stateMpc.coeffRef(8, 0) = 0;
            stateMpc.coeffRef(10, 0) = 0;
            stateMpc.coeffRef(11, 0) = 0;
            mpc_solver->initStatus = true;

            if (mpc_solver->solveMpcQp(stateMpc, real_time))            
            {
                ROS_WARN("come on! Your disturbance too fierce!");
                publish_cmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, 0);
                emergency_stop = true;
            }
            else
            {
                fail_times = 0;
            }
        }
        else
        {
            stateMpc.coeffRef(2, 0) = mpc_solver->statePredict.coeffRef(2, 1); // ax
            stateMpc.coeffRef(5, 0) = mpc_solver->statePredict.coeffRef(5, 1); // ay
            stateMpc.coeffRef(8, 0) = mpc_solver->statePredict.coeffRef(8, 1); // az
            stateMpc.coeffRef(10, 0) = mpc_solver->statePredict.coeffRef(10, 1); // vtheta
            stateMpc.coeffRef(11, 0) = mpc_solver->statePredict.coeffRef(11, 1); // atheta

            if (mpc_solver->solveMpcQp(stateMpc, real_time))
            {
                fail_times++;
            }
            else
            {
                fail_times = 0;
            }
        }

        state_predict_done = true;

        theta_pub_.publish(mpc_solver->displayPtr->theta_msg);
        predict_pub_.publish(mpc_solver->displayPtr->trajPred_msg);
    }

    void TrajTracker::cmd_callback(const ros::TimerEvent &e)
    {
        /* no publishing before receive traj_ and have heartbeat */
        if (heartbeat_time_.toSec() <= 1e-5)
        {
            // ROS_ERROR_ONCE("[traj_server] No heartbeat from the planner received");
            return;
        }
        if (!receive_traj_)
            return;

        ros::Time time_now = ros::Time::now();

        if ((time_now - heartbeat_time_).toSec() > 0.5)
        {
            ROS_ERROR("[traj_server] Lost heartbeat from the planner, is it dead?");

            receive_traj_ = false;
            publish_cmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, 0);
        }
        
        static ros::Time time_last = ros::Time::now();

        Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), jer(Eigen::Vector3d::Zero());
        std::pair<double, double> yaw_yawdot(0, 0);

        double t_cur = enable_mpc ? traj_->findNearestTime(pDrone) : (time_now - start_time_).toSec();
        double eps = 0.1;

        traj_tracker::posCtrlDebug debug_msg;

        debug_msg.real_time = t_cur;
        debug_msg.des_time = t_cur;
        debug_msg.des_time_dot = 1;

        if ( ((enable_mpc && (traj_duration_-t_cur) > eps) || (!enable_mpc && t_cur < traj_duration_)) && t_cur >= 0.0)
        {
            if(enable_mpc)
            {
                if(state_predict_done && !emergency_stop)
                {      
                    std::lock_guard<std::mutex> lock(mpc_mutex);                    
                    
                    real_time += 0.01;
                    if(real_time >= traj_duration_)
                        real_time = traj_duration_;
                    
                    double deltaT = (ros::Time::now() - tMpc).toSec();
                    stateCmd = stateL + (stateR-stateL)*deltaT/mpcT;
                    
                    pos(0) = stateCmd.coeffRef(0,0);
                    pos(1) = stateCmd.coeffRef(3,0);
                    pos(2) = stateCmd.coeffRef(6,0);
                    vel(0) = stateCmd.coeffRef(1,0);
                    vel(1) = stateCmd.coeffRef(4,0);
                    vel(2) = stateCmd.coeffRef(7,0);
                    acc(0) = stateCmd.coeffRef(2,0);
                    acc(1) = stateCmd.coeffRef(5,0);
                    acc(2) = stateCmd.coeffRef(8,0);

                    debug_msg.real_time = real_time;
                    debug_msg.des_time = stateCmd.coeffRef(9,0);
                    debug_msg.des_time_dot = stateCmd.coeffRef(10,0);
                }
                else
                    return;
            }
            else
            {
                pos = traj_->getPos(t_cur);
                vel = traj_->getVel(t_cur);
                acc = traj_->getAcc(t_cur);
                jer = traj_->getJer(t_cur);
            }

            /*** calculate yaw ***/
            yaw_yawdot = calculate_yaw(t_cur, pos, (time_now - time_last).toSec());
            /*** calculate yaw ***/

            time_last = time_now;
            last_yaw_ = yaw_yawdot.first;

            slowly_flip_yaw_target_ = yaw_yawdot.first + M_PI;
            if (slowly_flip_yaw_target_ > M_PI)
            slowly_flip_yaw_target_ -= 2 * M_PI;
            if (slowly_flip_yaw_target_ < -M_PI)
            slowly_flip_yaw_target_ += 2 * M_PI;
            constexpr double CENTER[2] = {0.0, 0.0};
            slowly_turn_to_center_target_ = atan2(CENTER[1] - pos(1), CENTER[0] - pos(0));

            // publish
            publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
            finished = false;
        }
        else if ( ((enable_mpc && (traj_duration_-t_cur) <= eps) || (!enable_mpc && t_cur >= traj_duration_)) && flip_yaw_at_end_)
        {
            if (finished)
                return;

            /* hover when finished traj_ */
            pos = traj_->getPos(traj_duration_);
            vel.setZero();
            acc.setZero();
            jer.setZero();

            if (slowly_flip_yaw_target_ > 0)
            {
                last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
                yaw_yawdot.second = M_PI / 2;
                if (last_yaw_ >= slowly_flip_yaw_target_)
                {
                    finished = true;
                }
            }
            else
            {
                last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
                yaw_yawdot.second = -M_PI / 2;
                if (last_yaw_ <= slowly_flip_yaw_target_)
                {
                    finished = true;
                }
            }

            yaw_yawdot.first = last_yaw_;
            time_last = time_now;

            publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
        }
        else if ( ((enable_mpc && (traj_duration_-t_cur) <= eps) || (!enable_mpc && t_cur >= traj_duration_)) && turn_yaw_to_center_at_end_)
        {
            if (finished)
                return;

            /* hover when finished traj_ */
            pos = traj_->getPos(traj_duration_);
            vel.setZero();
            acc.setZero();
            jer.setZero();

            double d_yaw = last_yaw_ - slowly_turn_to_center_target_;
            if (d_yaw >= M_PI)
            {
                last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
                yaw_yawdot.second = M_PI / 2;
                if (last_yaw_ > M_PI)
                    last_yaw_ -= 2 * M_PI;
            }
            else if (d_yaw <= -M_PI)
            {
                last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
                yaw_yawdot.second = -M_PI / 2;
                if (last_yaw_ < -M_PI)
                    last_yaw_ += 2 * M_PI;
            }
            else if (d_yaw >= 0)
            {
                last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
                yaw_yawdot.second = -M_PI / 2;
                if (last_yaw_ <= slowly_turn_to_center_target_)
                    finished = true;
            }
            else
            {
                last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
                yaw_yawdot.second = M_PI / 2;
                if (last_yaw_ >= slowly_turn_to_center_target_)
                    finished = true;
            }

            yaw_yawdot.first = last_yaw_;
            time_last = time_now;

            publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
        }

        if(enable_debug)
        {
            Eigen::Vector3d debug_des_pos, debug_des_vel, debug_des_acc;
            double debug_traj_time = 0.0;
            {
                std::lock_guard<std::mutex> lock(mpc_mutex);
                debug_traj_time = debug_msg.real_time;
                debug_traj_time = std::min(std::max(debug_traj_time, 0.0), traj_duration_);
                debug_des_pos = traj_->getPos(debug_traj_time);
                debug_des_vel = traj_->getVel(debug_traj_time);
                debug_des_acc = traj_->getAcc(debug_traj_time);

                debug_msg.pos[0] = pDrone[0];
                debug_msg.pos[1] = pDrone[1];
                debug_msg.pos[2] = pDrone[2];
                debug_msg.vel[0] = vDrone[0];
                debug_msg.vel[1] = vDrone[1];
                debug_msg.vel[2] = vDrone[2];
                debug_msg.acc[0] = aDrone[0];
                debug_msg.acc[1] = aDrone[1];
                debug_msg.acc[2] = aDrone[2];
            }

            debug_msg.real_time = debug_traj_time;

            debug_msg.des_pos[0] = debug_des_pos[0];
            debug_msg.des_pos[1] = debug_des_pos[1];
            debug_msg.des_pos[2] = debug_des_pos[2];
            debug_msg.des_vel[0] = debug_des_vel[0];
            debug_msg.des_vel[1] = debug_des_vel[1];
            debug_msg.des_vel[2] = debug_des_vel[2];
            debug_msg.des_acc[0] = debug_des_acc[0];
            debug_msg.des_acc[1] = debug_des_acc[1];
            debug_msg.des_acc[2] = debug_des_acc[2];
            
            debug_pub_.publish(debug_msg);
        }
    }
}
