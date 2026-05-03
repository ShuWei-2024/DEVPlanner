#include <traj_tracker/osqp_interface.h>
#include <iostream>

using namespace std;
using namespace Eigen;

namespace osqp
{
    OSQPInterface::OSQPInterface()
    {
        settings = new OSQPSettings;
        data = new OSQPData;
    }

    OSQPInterface::~OSQPInterface()
    {
        delete settings;
        delete data;
        if (work)
        {
            osqp_cleanup(work);
        }
    }

    int OSQPInterface::updateMatrices(
        Eigen::SparseMatrix<double>& Q_,
        Eigen::SparseMatrix<double>& c_,
        Eigen::SparseMatrix<double>& A_,
        Eigen::SparseMatrix<double>& b_,
        Eigen::SparseMatrix<double>& C_,
        Eigen::SparseMatrix<double>& clow_,
        Eigen::SparseMatrix<double>& cupp_,
        Eigen::SparseMatrix<double>& xlow_,
        Eigen::SparseMatrix<double>& xupp_,
        int warmStart
    )
    {
        // change Q_ upper triangular
        Q_ = Q_.triangularView<Upper>();
        // compress the matrices for osqp data
        Q_.makeCompressed();
        c_.makeCompressed();
        A_.makeCompressed();
        b_.makeCompressed();
        C_.makeCompressed();
        clow_.makeCompressed();
        cupp_.makeCompressed();
        xlow_.makeCompressed();
        xupp_.makeCompressed();

        data->n = Q_.rows();
        data->m = C_.rows();
        // use the eigen sparse ptrs make it faster
        data->P = csc_matrix(data->n, data->n, Q_.nonZeros(),
            Q_.valuePtr(), Q_.innerIndexPtr(), Q_.outerIndexPtr());
        q_buf_.resize(c_.rows());
        for (int i = 0; i < c_.rows(); ++i)
        {
            q_buf_[i] = c_.coeffRef(i, 0);
        }
        data->q = q_buf_.data();
        data->A = csc_matrix(data->m, data->n, C_.nonZeros(),
            C_.valuePtr(), C_.innerIndexPtr(), C_.outerIndexPtr());
        l_buf_.resize(clow_.rows());
        for (int i = 0; i < clow_.rows(); ++i)
        {
            l_buf_[i] = clow_.coeffRef(i, 0);
        }
        data->l = l_buf_.data();
        u_buf_.resize(cupp_.rows());
        for (int i = 0; i < cupp_.rows(); ++i)
        {
            u_buf_[i] = cupp_.coeffRef(i, 0);
        }
        data->u = u_buf_.data();
        if (settings) osqp_set_default_settings(settings);
        settings->warm_start = warmStart;
        if (work)
        {
            osqp_cleanup(work);
            work = nullptr;
        }
        exitflag = osqp_setup(&work, data, settings);
        if (exitflag != 0)
        {
            work = nullptr;
            return exitflag;
        }
        
        return 0;
    }

    int OSQPInterface::solveQP()    
    {
        if (!work)
        {
            return -1;
        }
        // Solve Problem
        return osqp_solve(work);
    }
    
    int OSQPInterface::solveStatus()
    {
        if (!work)
        {
            return -1;
        }
        return work->info->status_val;
    }

    OSQPSolution* OSQPInterface::solPtr()
    {
        if (!work)
        {
            return nullptr;
        }
        return work->solution;
    }
}// namespace osqp
