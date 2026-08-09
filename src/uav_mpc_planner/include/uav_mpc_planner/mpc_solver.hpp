#ifndef UAV_MPC_PLANNER__MPC_SOLVER_HPP_
#define UAV_MPC_PLANNER__MPC_SOLVER_HPP_

#include <casadi/casadi.hpp>
#include <vector>

namespace uav_mpc_planner
{

class MPCSolver
{
public:
    MPCSolver(double dt = 0.05, int N = 20);
    ~MPCSolver();

    // current_state: 6x1 [px, py, pz, vx, vy, vz]
    // target_trajectory: 3xN, target points over the horizon
    // obstacle_pos: 3x1 [x, y, z]
    // Returns the first optimal control input [ax, ay, az]
    std::vector<double> solve(const std::vector<double>& current_state,
                              const std::vector<std::vector<double>>& target_trajectory,
                              const std::vector<double>& obstacle_pos);

private:
    void setup_solver();

    double dt_;
    int N_;
    int nx_;
    int nu_;
    
    casadi::Opti opti_;
    
    casadi::MX X_;
    casadi::MX U_;
    
    casadi::MX x0_;
    casadi::MX p_target_;
    casadi::MX p_obs_;
};

} // namespace uav_mpc_planner

#endif // UAV_MPC_PLANNER__MPC_SOLVER_HPP_
