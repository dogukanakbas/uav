#include "uav_mpc_planner/mpc_solver.hpp"
#include <iostream>
#include <cmath>

using namespace casadi;

namespace uav_mpc_planner
{

MPCSolver::MPCSolver(double dt, int N)
: dt_(dt), N_(N), nx_(6), nu_(3)
{
    setup_solver();
}

MPCSolver::~MPCSolver()
{
}

void MPCSolver::setup_solver()
{
    opti_ = Opti();

    // Variables
    X_ = opti_.variable(nx_, N_ + 1);
    U_ = opti_.variable(nu_, N_);

    // Parameters
    x0_ = opti_.parameter(nx_, 1);
    p_target_ = opti_.parameter(3, N_);
    p_obs_ = opti_.parameter(3, 1);

    // Weights
    std::vector<double> q_diag = {15.0, 15.0, 20.0};
    MX Q = MX::diag(q_diag);
    
    std::vector<double> rv_diag = {1.0, 1.0, 1.0};
    MX R_v = MX::diag(rv_diag);
    
    std::vector<double> ru_diag = {0.5, 0.5, 0.5};
    MX R_u = MX::diag(ru_diag);

    // Limits
    double v_xy_max = 15.0;
    double v_z_max = 5.0;
    double a_max = 5.0;
    double r_safe = 2.0;
    double r_margin = 0.5;

    MX cost = 0;

    // Initial condition
    opti_.subject_to(X_(Slice(), 0) == x0_);

    for (int k = 0; k < N_; ++k) {
        MX x_k = X_(Slice(), k);
        MX u_k = U_(Slice(), k);

        MX p_k = x_k(Slice(0, 3));
        MX v_k = x_k(Slice(3, 6));

        // 1. Cost function
        MX p_err = p_k - p_target_(Slice(), k);
        cost += mtimes(mtimes(p_err.T(), Q), p_err);
        cost += mtimes(mtimes(v_k.T(), R_v), v_k);
        cost += mtimes(mtimes(u_k.T(), R_u), u_k);

        // 2. Dynamics (Double Integrator)
        MX x_next = x_k + dt_ * vertcat(v_k, u_k);
        opti_.subject_to(X_(Slice(), k + 1) == x_next);

        // 3. Constraints
        // Max horizontal speed
        opti_.subject_to(pow(v_k(0), 2) + pow(v_k(1), 2) <= pow(v_xy_max, 2));
        
        // Max vertical speed
        opti_.subject_to(-v_z_max <= v_k(2));
        opti_.subject_to(v_k(2) <= v_z_max);
        
        // Max acceleration
        opti_.subject_to(pow(u_k(0), 2) + pow(u_k(1), 2) + pow(u_k(2), 2) <= pow(a_max, 2));

        // Obstacle avoidance
        MX dist_sq = pow(p_k(0) - p_obs_(0), 2) + pow(p_k(1) - p_obs_(1), 2) + pow(p_k(2) - p_obs_(2), 2);
        opti_.subject_to(dist_sq >= pow(r_safe + r_margin, 2));
    }

    // Terminal cost
    MX p_N = X_(Slice(0, 3), N_);
    MX p_err_N = p_N - p_target_(Slice(), N_ - 1);
    cost += mtimes(mtimes(p_err_N.T(), Q), p_err_N);

    opti_.minimize(cost);

    // Solver Settings (IPOPT silent mode)
    Dict p_opts;
    p_opts["expand"] = true;
    Dict s_opts;
    s_opts["max_iter"] = 100;
    s_opts["print_level"] = 0;
    s_opts["sb"] = "yes"; // suppresses ipopt banner
    opti_.solver("ipopt", p_opts, s_opts);
}

std::vector<double> MPCSolver::solve(const std::vector<double>& current_state,
                                     const std::vector<std::vector<double>>& target_trajectory,
                                     const std::vector<double>& obstacle_pos)
{
    opti_.set_value(x0_, current_state);
    
    casadi::DM target_dm = casadi::DM::zeros(3, N_);
    for (int k = 0; k < N_; ++k) {
        for (int i = 0; i < 3; ++i) {
            target_dm(i, k) = target_trajectory[k][i];
        }
    }
    opti_.set_value(p_target_, target_dm);
    opti_.set_value(p_obs_, casadi::DM(obstacle_pos));

    try {
        OptiSol sol = opti_.solve();
        std::vector<double> u_opt(sol.value(U_(Slice(), 0)).get_elements());
        return u_opt;
    } catch (std::exception& e) {
        std::cerr << "MPC solve failed: " << e.what() << std::endl;
        std::vector<double> u_debug(opti_.debug().value(U_(Slice(), 0)).get_elements());
        return u_debug;
    }
}

} // namespace uav_mpc_planner
