#include "controller1.h"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <uav_utils/converters.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <geometry_msgs/QuaternionStamped.h>
#include <boost/format.hpp>
#include "std_msgs/Float32.h"

using namespace std;
using namespace Eigen;
using std::cout;
using std::endl;
using namespace uav_utils;

LinearControl::LinearControl(Parameter_t &param) : param_(param) {

    resetThrustMapping();
}

// void LinearControl::DLQR(const Eigen::MatrixXd &A, 
//     const Eigen::MatrixXd &B, const Eigen::MatrixXd &Q,
//     const Eigen::MatrixXd &R, const double tolerance,
//     const int max_num_iteration, Eigen::MatrixXd *ptr_K) {


//     if (A.rows() != A.cols() || B.rows() != A.rows() || Q.rows() != Q.cols() ||
//         Q.rows() != A.rows() || R.rows() != R.cols() || R.rows() != B.cols()) {
        
//         ROS_ERROR("LQR solver: one or more matrices have incompatible dimensions.");
//     }

//     Eigen::MatrixXd M = Eigen::MatrixXd::Zero(Q.rows(), R.cols());
//     Eigen::MatrixXd AT = A.transpose();
//     Eigen::MatrixXd BT = B.transpose();
//     Eigen::MatrixXd MT = M.transpose();

//     // Solves a discrete-time Algebraic Riccati equation (DARE)
//     // Calculate Matrix Difference Riccati Equation, initialize P and Q
//     Eigen::MatrixXd P = Q;
//     uint num_iteration = 0;
//     double diff = std::numeric_limits<double>::max();

//     while (num_iteration++ < max_num_iteration && diff > tolerance) {

//         Eigen::MatrixXd P_next =
//             AT * P * A -
//             (AT * P * B + M) * (R + BT * P * B).inverse() * (BT * P * A + MT) + Q;
//         // check the difference between P and P_next
//         diff = fabs((P_next - P).maxCoeff());
//         P = P_next;
//     }

//     if (num_iteration >= max_num_iteration) {
//         ROS_ERROR ("LQR solver cannot converge to a solution, last consecutive result diff is: %f", diff);
//     } else {
//         ROS_ERROR ("LQR solver converged at iteration: %d, max consecutive result diff.: %f",  num_iteration, diff);
//     }
//     *ptr_K = (R + BT * P * B).inverse() * (BT * P * A + MT);

// }

/**
 * https://github.com/schlagenhauf/lqr_solve/blob/master/lqr_solve.cpp
 * @brief Computes the LQR gain matrix (usually denoted K) for a discrete time
 * infinite horizon problem.
 *
 * @param A State matrix of the underlying system
 * @param B Input matrix of the underlying system
 * @param Q Weight matrix penalizing the state
 * @param R Weight matrix penalizing the controls
 * @param N Weight matrix penalizing state / control pairs
 * @param K Pointer to the generated matrix (has to be a double/dynamic size
 * matrix!)
 * @param eps Delta between iterations that determines when convergence is
 * reached
 */

void LinearControl::DARE(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B, const Eigen::MatrixXd &Q, const Eigen::MatrixXd &R,
                    const Eigen::MatrixXd &N, Eigen::MatrixXd *K, const double eps ) {
  // check if dimensions are compatible
  if (A.rows() != A.cols() || B.rows() != A.rows() || Q.rows() != Q.cols() ||
      Q.rows() != A.rows() || R.rows() != R.cols() || R.rows() != B.cols() ||
      N.rows() != A.rows() || N.cols() != B.cols()) {
    std::cout << "One or more matrices have incompatible dimensions. Aborting."
              << std::endl;
  }

  // precompute as much as possible
  Eigen::MatrixXd B_T = B.transpose();
  Eigen::MatrixXd Acal = A - B * R.inverse() * N.transpose();
  Eigen::MatrixXd Acal_T = Acal.transpose();
  Eigen::MatrixXd Qcal = Q - N * R.inverse() * N.transpose();

  // initialize P with Q
  Eigen::MatrixXd P = Q;

  // iterate until P converges
  unsigned int numIterations = 0;
  Eigen::MatrixXd Pold = P;
  while (true) {
    numIterations++;

    // compute new P
    P = Acal_T * P * Acal -
        Acal_T * P * B * (R + B_T * P * B).inverse() * B_T * P * Acal + Qcal;

    // update delta
    Eigen::MatrixXd delta = P - Pold;
    if (fabs(delta.maxCoeff()) < eps) {
    //   std::cout << "Number of iterations until convergence: " << numIterations
    //             << std::endl;
      break;
    }
    Pold = P;
  }

  // compute K from P
  *K = (R + B_T * P * B).inverse() * (B_T * P * A + N.transpose());
}

quadrotor_msgs::Px4ctrlDebug
LinearControl::DLQR_Control(const Desired_State_t &des,
    const Odom_Data_t &odom,
    const Imu_Data_t &imu, 
    Controller_Output_t &u) {

    Eigen::Vector3d des_acc(0.0, 0.0, 0.0);
    dt = 1.0 / (double)param_.ctrl_freq_max;
    // [[1, 0, dt, 0],
    //  [0, 1, 0, dt],
    //  [0, 0, 1, 0],
    //  [0, 0, 0, 1]]
    A = Eigen::MatrixXd::Identity(4, 4);
    A(0, 2) = dt;
    A(1, 3) = dt;
    B = Eigen::MatrixXd::Zero(4, 2);
    B(2, 0) = dt;
    B(3, 1) = dt;
    // [[0, 0],
    // [0, 0],
    // [dt, 0],
    // [0, dt]]
    Q = 2 * Eigen::MatrixXd::Identity(4,4);
	R = 0.1* Eigen::MatrixXd::Identity(2,2);
    N= Eigen::MatrixXd::Zero(4, 2);
    DARE(A, B, Q, R, N, &K,1e-15);
    // std::cout << K << std::endl;

    const Eigen::Vector4d state_des = Eigen::Vector4d(des.p(0), des.p(1), des.v(0), des.v(1));
    const Eigen::Vector4d state_now = Eigen::Vector4d(odom.p(0), odom.p(1), odom.v(0), odom.v(1));
    const Eigen::Vector2d des_a = Eigen::Vector2d(des.a(0), des.a(1));
    Eigen::Vector2d out_acc = -K * (  state_now-state_des) + des_a;

    des_acc(0) = out_acc(0);
    des_acc(1) = out_acc(1);
    des_acc(2) = param_.normal_gain.Kv2* (des.v(2) - odom.v(2)) + param_.normal_gain.Kp2 * (des.p(2) - odom.p(2))+des.a(2);
    des_acc += Eigen::Vector3d(0,0,param_.gra);
    
    u.thrust = computeDesiredCollectiveThrustSignal(des_acc);
    double roll,pitch,yaw,yaw_imu;
    double yaw_odom = fromQuaternion2yaw(odom.q);
    double sin = std::sin(yaw_odom);
    double cos = std::cos(yaw_odom);
    roll = (des_acc(0) * sin - des_acc(1) * cos )/ param_.gra;
    pitch = (des_acc(0) * cos + des_acc(1) * sin )/ param_.gra;
    
    yaw_imu = fromQuaternion2yaw(imu.q);//根据四元数计算出欧拉角，ros的odom消息机制为ZYX，无人机的是ZXY
    // Eigen::Quaterniond q = Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())
    //   * Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())
    //   * Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY());
    Eigen::Quaterniond q = Eigen::AngleAxisd(des.yaw,Eigen::Vector3d::UnitZ())
    * Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())
    * Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX());
    u.q = imu.q * odom.q.inverse() * q;// Align with FCU frame

    debug_msg_.des_v_x = des.v(0);
    debug_msg_.des_v_y = des.v(1);
    debug_msg_.des_v_z = des.v(2);

    debug_msg_.des_a_x = des_acc(0);
    debug_msg_.des_a_y = des_acc(1);
    debug_msg_.des_a_z = des_acc(2);

    debug_msg_.des_q_x = u.q.x();
    debug_msg_.des_q_y = u.q.y();
    debug_msg_.des_q_z = u.q.z();
    debug_msg_.des_q_w = u.q.w();

    debug_msg_.des_thr = u.thrust;
  
    // Used for thrust-accel mapping estimation
    timed_thrust_.push(std::pair<ros::Time, double>(ros::Time::now(), u.thrust));
    while (timed_thrust_.size() > 100) {

        timed_thrust_.pop();
    }
    return debug_msg_;
}


/*
  Fast_250 low_level_controller 
  compute u.thrust and u.q, controller gains and other parameters are in param_ 
*/

quadrotor_msgs::Px4ctrlDebug
LinearControl::calculateControl(const Desired_State_t &des,
    const Odom_Data_t &odom,
    const Imu_Data_t &imu, 
    Controller_Output_t &u) {

    //compute disired acceleration
    Eigen::Vector3d des_acc(0.0, 0.0, 0.0);
    Eigen::Vector3d Kp,Kv;
    Kp << param_.normal_gain.Kp0, param_.normal_gain.Kp1, param_.normal_gain.Kp2;
    Kv << param_.normal_gain.Kv0, param_.normal_gain.Kv1, param_.normal_gain.Kv2;
    des_acc = des.a + Kv.asDiagonal() * (des.v - odom.v) + Kp.asDiagonal() * (des.p - odom.p);
    des_acc += Eigen::Vector3d(0,0,param_.gra);

    u.thrust = computeDesiredCollectiveThrustSignal(des_acc);

    //计算角度输出给姿态控制器
    double roll,pitch,yaw,yaw_imu;
    double yaw_odom = fromQuaternion2yaw(odom.q);
    double sin = std::sin(yaw_odom);
    double cos = std::cos(yaw_odom);
    roll = (des_acc(0) * sin - des_acc(1) * cos )/ param_.gra;
    pitch = (des_acc(0) * cos + des_acc(1) * sin )/ param_.gra;
    // yaw = fromQuaternion2yaw(des.q);
    yaw_imu = fromQuaternion2yaw(imu.q);//根据四元数计算出欧拉角，ros的odom消息机制为ZYX，无人机的是ZXY
    // Eigen::Quaterniond q = Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())
    //   * Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())
    //   * Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY());
    Eigen::Quaterniond q = Eigen::AngleAxisd(des.yaw,Eigen::Vector3d::UnitZ())
    * Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())
    * Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX());
    u.q = imu.q * odom.q.inverse() * q;// Align with FCU frame
    
    debug_msg_.des_p_x = des.p(0);
    debug_msg_.des_p_y = des.p(1);
    debug_msg_.des_p_z = des.p(2);
    debug_msg_.des_yaw = des.yaw;

    debug_msg_.des_v_x = des.v(0);
    debug_msg_.des_v_y = des.v(1);
    debug_msg_.des_v_z = des.v(2);

    debug_msg_.des_a_x = des_acc(0);
    debug_msg_.des_a_y = des_acc(1);
    debug_msg_.des_a_z = des_acc(2);

    debug_msg_.des_q_x = u.q.x();
    debug_msg_.des_q_y = u.q.y();
    debug_msg_.des_q_z = u.q.z();
    debug_msg_.des_q_w = u.q.w();

    debug_msg_.des_thr = u.thrust;
  
    // Used for thrust-accel mapping estimation
    timed_thrust_.push(std::pair<ros::Time, double>(ros::Time::now(), u.thrust));
    while (timed_thrust_.size() > 100) {

        timed_thrust_.pop();
    }
    return debug_msg_;
  
}

quadrotor_msgs::Px4ctrlDebug
LinearControl::calculateControlAC(const Desired_State_t &des,
                                const Odom_Data_t &odom,
                                const Imu_Data_t &imu, 
                                Controller_Output_t &u) {

    //compute disired acceleration
    Eigen::Vector3d des_acc(0.0, 0.0, 0.0), des_vel(0.0, 0.0, 0.0);
    Eigen::Vector3d Kp, Kv, Kvi, Kvd, ev, evd;
    Kp << param_.normal_gain.Kp0, param_.normal_gain.Kp1, param_.normal_gain.Kp2;
    Kv << param_.normal_gain.Kv0, param_.normal_gain.Kv1, param_.normal_gain.Kv2;
    Kvi << param_.normal_gain.Kvi0, param_.normal_gain.Kvi0, param_.normal_gain.Kvi0;
    Kvd << param_.normal_gain.Kvd0, param_.normal_gain.Kvd0, param_.normal_gain.Kvd0;
    dt = 1.0 / (double)param_.ctrl_freq_max;
    
    des_vel = des.v + Kp.asDiagonal() * (des.p - odom.p);
    ev = des_vel - odom.v;
    int_e_v += ev * dt;
    evd = (pre_e_v - ev) / dt;
    pre_e_v = ev;
    
    des_acc = des.a + Kv.asDiagonal() * ev + Kvi.asDiagonal() * int_e_v + Kvd.asDiagonal() * evd;
    des_acc += Eigen::Vector3d(0, 0, param_.gra);

    u.thrust = computeDesiredCollectiveThrustSignal(des_acc);
    
    const double EPS = 1e-6;
    double a_norm = des_acc.norm();
    if (a_norm < EPS) {
        // 退化处理：加速度太小，无法确定方向，保持上次姿态
        u.q = odom.q;
    }
    else
    {
        // b3：机体 z 轴在世界系下的方向（推力方向）
        Eigen::Vector3d b3 = des_acc / a_norm;

        // ------ 限制机体Z轴 <= max_angle
        Eigen::Vector3d ez(0, 0, 1);
        double cos_max = std::cos(param_.max_angle);
        double cos_theta = b3.dot(ez);

        if (cos_theta < cos_max) {
            Eigen::Vector3d t = b3 - cos_theta * ez;
            double t_norm = t.norm();
            if (t_norm < EPS) {
                t = Eigen::Vector3d(1, 0, 0);
                t_norm = 1.0;
            }
            Eigen::Vector3d t_hat = t / t_norm;
            b3 = cos_max * ez + std::sin(param_.max_angle) * t_hat;
            b3.normalize();
        }

        // 期望水平朝向投影
        Eigen::Vector3d b1c(std::cos(des.yaw), std::sin(des.yaw), 0.0);

        // b2 = normalized(b3 x b1c)，若退化则用备用向量
        Eigen::Vector3d cross = b3.cross(b1c);
        double cross_norm = cross.norm();

        Eigen::Vector3d b2;
        if (cross_norm < EPS) {
            // b3 与 b1c 近似共线。选择一个与 b3 不共线的备用水平向量
            Eigen::Vector3d alt(-std::sin(des.yaw), std::cos(des.yaw), 0.0); // 90° 旋转的水平向量
            cross = b3.cross(alt);
            cross_norm = cross.norm();
            
            if (cross_norm < EPS) {
                // 极端退化（几乎不可能同时发生），取任意垂直基
                // 例如若 b3 接近 [0,0,±1]，设 b2 = [0,1,0]
                b2 = Eigen::Vector3d::UnitY();
            } else {
                b2 = cross / cross_norm;
            }
        } else {
            b2 = cross / cross_norm;
        }

        Eigen::Vector3d b1 = b2.cross(b3);

        Eigen::Matrix3d Rdes;
        Rdes.col(0) = b1;
        Rdes.col(1) = b2;
        Rdes.col(2) = b3;

        u.q = Eigen::Quaterniond(Rdes);
    }

    u.q = imu.q * odom.q.inverse() * u.q;

    debug_msg_.des_p_x = des.p(0);
    debug_msg_.des_p_y = des.p(1);
    debug_msg_.des_p_z = des.p(2);
    debug_msg_.des_yaw = des.yaw;

    debug_msg_.des_v_x = des.v(0);
    debug_msg_.des_v_y = des.v(1);
    debug_msg_.des_v_z = des.v(2);

    debug_msg_.des_a_x = des_acc(0);
    debug_msg_.des_a_y = des_acc(1);
    debug_msg_.des_a_z = des_acc(2);

    debug_msg_.des_q_x = u.q.x();
    debug_msg_.des_q_y = u.q.y();
    debug_msg_.des_q_z = u.q.z();
    debug_msg_.des_q_w = u.q.w();

    debug_msg_.des_thr = u.thrust;
    
    // Used for thrust-accel mapping estimation
    timed_thrust_.push(std::pair<ros::Time, double>(ros::Time::now(), u.thrust));
    while (timed_thrust_.size() > 100) {

        timed_thrust_.pop();
    }

    return debug_msg_;
}

/*
  compute throttle percentage 
*/
double LinearControl::computeDesiredCollectiveThrustSignal(
    const Eigen::Vector3d &des_acc) {

    double throttle_percentage(0.0);

    /* compute throttle, thr2acc has been estimated before */
    throttle_percentage = des_acc(2) / thr2acc_;

    return throttle_percentage;
}

bool LinearControl::estimateThrustModel(
    const Eigen::Vector3d &est_a) {

    ros::Time t_now = ros::Time::now();
    while (timed_thrust_.size() >= 1) {

        // Choose data before 35~45ms ago
        std::pair<ros::Time, double> t_t = timed_thrust_.front();
        double time_passed = (t_now - t_t.first).toSec();
        if (time_passed > 0.045) {// 45ms
        
            // printf("continue, time_passed=%f\n", time_passed);
            timed_thrust_.pop();
            continue;
        }
        if (time_passed < 0.035) {// 35ms
        
            // printf("skip, time_passed=%f\n", time_passed);
            return false;
        }

        /***********************************************************/
        /* Recursive least squares algorithm with vanishing memory */
        /***********************************************************/
        double thr = t_t.second;
        timed_thrust_.pop();

        /***********************************/
        /* Model: est_a(2) = thr1acc_ * thr */
        /***********************************/
        double gamma = 1 / (rho2_ + thr * P_ * thr);
        double K = gamma * P_ * thr;
        thr2acc_ = thr2acc_ + K * (est_a(2) - thr * thr2acc_);
        P_ = (1 - K * thr) * P_ / rho2_;
        if (param_.thr_map.print_val) 
            printf("%6.3f,%6.3f,%6.3f,%6.3f\n", thr2acc_, gamma, K, P_);
        //fflush(stdout);

        debug_msg_.hover_percentage = thr2acc_;
        return true;
    }
    return false;
}

void LinearControl::resetThrustMapping(void) {
    thr2acc_ = param_.gra / param_.thr_map.hover_percentage;
    P_ = 1e6;
    
    pre_e_v(0) = 0; pre_e_v(1) = 0; pre_e_v(2) = 0;
    int_e_v(0) = 0; int_e_v(1) = 0; int_e_v(2) = 0;
}

void LinearControl::normalizeWithGrad(const Eigen::Vector3d &x,
    const Eigen::Vector3d &xd,
    Eigen::Vector3d &xNor,
    Eigen::Vector3d &xNord) const {

    const double xSqrNorm = x.squaredNorm();
    const double xNorm = sqrt(xSqrNorm);
    xNor = x / xNorm;
    xNord = (xd - x * (x.dot(xd) / xSqrNorm)) / xNorm;
    return;
}

double LinearControl::fromQuaternion2yaw(Eigen::Quaterniond q) {
    double yaw = atan2(2 * (q.x()*q.y() + q.w()*q.z()), q.w()*q.w() + q.x()*q.x() - q.y()*q.y() - q.z()*q.z());
    return yaw;
}