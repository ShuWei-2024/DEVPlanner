#ifndef _POLY_TRAJ_OPTIMIZER_H_
#define _POLY_TRAJ_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <map_manager/dynamicMap.h>
#include <path_searching/dyn_a_star.h>
#include <ros/ros.h>
#include "lbfgs.hpp"
#include "flatness.hpp"
#include <traj_utils/plan_container.hpp>
#include "poly_traj_utils.hpp"
#include <dev_common/config.h>

namespace DEVPlanner
{
    class ConstraintPoints
    {
    public:
        int cp_size; // deformation points
        Eigen::MatrixXd points;
        std::vector<std::vector<Eigen::Vector3d>> base_point; // The point at the statrt of the direction vector (collision point)
        std::vector<std::vector<Eigen::Vector3d>> direction;  // Direction vector, must be normalized.
        std::vector<bool> flag_temp;                          // A flag that used in many places. Initialize it everytime before using it.

        void resize_cp(const int size_set)
        {
            cp_size = size_set;

            base_point.clear();
            direction.clear();
            flag_temp.clear();

            points.resize(3, size_set);
            base_point.resize(cp_size);
            direction.resize(cp_size);
            flag_temp.resize(cp_size);
        }

        void segment(ConstraintPoints &buf, const int start, const int end)
        {
            if (start < 0 || end >= cp_size || points.rows() != 3)
            {
                ROS_ERROR("Wrong segment index! start=%d, end=%d", start, end);
                return;
            }

            buf.resize_cp(end - start + 1);
            buf.points = points.block(0, start, 3, end - start + 1);
            buf.cp_size = end - start + 1;
            for (int i = start; i <= end; i++)
            {
                buf.base_point[i - start] = base_point[i];
                buf.direction[i - start] = direction[i];
            }
        }

        static inline int two_thirds_id(Eigen::MatrixXd &points, const bool touch_goal)
        {
            return touch_goal ? points.cols() - 1 : points.cols() - 1 - (points.cols() - 2) / 3;
        }

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    };

    class PolyTrajOptimizer
    {
    public:
        PolyTrajOptimizer(Config& conf): config_(conf) {}
        ~PolyTrajOptimizer() {}

        enum CHK_RET
        {
            OBS_FREE,
            ERR,
            FINISH
        };

        void setEnvironment(const mapManager::dynamicMap::Ptr& map);
        void setIfTouchGoal(const bool touch_goal) { touch_goal_ = touch_goal; }
        void delete_map();

        inline const poly_traj::MinJerkOpt &getMinJerkOpt(void) { return jerkOpt_; }

        /* check collision and set {p,v} pairs to constraint points */
        CHK_RET finelyCheckAndSetConstraintPoints(std::vector<std::pair<int, int>> &segments,
                                                const poly_traj::MinJerkOpt &pt_data,
                                                const bool flag_first_init /*= true*/);
        bool roughlyCheckConstraintPoints(void);
        bool computePointsToCheck(poly_traj::Trajectory &traj, int id_end, PtsChk_t &pts_check);
        bool optimizeTrajectory(const Eigen::MatrixXd &iniState, const Eigen::MatrixXd &finState,
                                const Eigen::MatrixXd &initInnerPts, const Eigen::VectorXd &initT,
                                double &final_cost);

        typedef unique_ptr<PolyTrajOptimizer> Ptr;
        
    private:
        /* callbacks by the L-BFGS optimizer */
        static double costFunctionCallback(void *func_data, const double *x, double *grad, const int n);

        static int earlyExitCallback(void *func_data, const double *x, const double *g,
                                    const double fx, const double xnorm, const double gnorm,
                                    const double step, int n, int k, int ls);

        /* mappings between real world time and unconstrained virtual time */
        template <typename EIGENVEC>
        void RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT);

        template <typename EIGENVEC>
        void VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT);

        template <typename EIGENVEC, typename EIGENVECGD>
        void VirtualTGradCost(const Eigen::VectorXd &RT, const EIGENVEC &VT,
                            const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
                            double &costT);

        bool obstacleGradCostPos(const int i_dp,
                                const Eigen::Vector3d &p,
                                Eigen::Vector3d &gradp,
                                double &costp);

        void attachPenaltyFunctional(const Eigen::VectorXd &T,
                                    const Eigen::MatrixX3d &coeffs,
                                    const double &smoothFactor,
                                    flatness::FlatnessMap &flatMap,
                                    double &cost,
                                    Eigen::VectorXd &gradT);
        
        bool allowRebound(void);

        enum FORCE_STOP_OPTIMIZE_TYPE
        {
            DONT_STOP,
            STOP_FOR_REBOUND,
            STOP_FOR_ERROR
        } force_stop_type_;

        AStar::Ptr a_star_;
        mapManager::dynamicMap::Ptr map_;
        ConstraintPoints cps_;

        Config& config_;
        poly_traj::MinJerkOpt jerkOpt_;
        flatness::FlatnessMap flatmap;

        bool touch_goal_;
        int variable_num_;       // optimization variables
        int piece_num_;          // poly traj piece numbers
        int iter_num_;           // iteration of the solver

        double t_now_;
    };

} // namespace DEVPlanner

#endif