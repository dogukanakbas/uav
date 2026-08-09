import casadi as ca
import numpy as np

class MPCSolver:
    def __init__(self, dt=0.05, N=20):
        self.dt = dt
        self.N = N
        self.nx = 6  # State: [px, py, pz, vx, vy, vz]
        self.nu = 3  # Control: [ax, ay, az]

        # Weights
        self.Q = np.diag([15.0, 15.0, 20.0])  # Position tracking error cost
        self.R_v = np.diag([1.0, 1.0, 1.0])    # Velocity cost
        self.R_u = np.diag([0.5, 0.5, 0.5])    # Control effort cost

        # Limits
        self.v_xy_max = 15.0
        self.v_z_max = 5.0
        self.a_max = 5.0
        self.r_safe = 2.0
        self.r_margin = 0.5  # Adding margin for extra safety

        self._setup_solver()

    def _setup_solver(self):
        self.opti = ca.Opti()

        # Variables
        self.X = self.opti.variable(self.nx, self.N + 1)
        self.U = self.opti.variable(self.nu, self.N)

        # Parameters (Inputs to the solver)
        self.x0 = self.opti.parameter(self.nx, 1)        # Current state
        self.p_target = self.opti.parameter(3, self.N)   # Target positions over horizon
        self.p_obs = self.opti.parameter(3, 1)           # Static obstacle position

        cost = 0

        # Initial Condition Constraint
        self.opti.subject_to(self.X[:, 0] == self.x0)

        for k in range(self.N):
            x_k = self.X[:, k]
            u_k = self.U[:, k]

            p_k = x_k[0:3]
            v_k = x_k[3:6]
            
            # 1. Cost Function
            p_err = p_k - self.p_target[:, k]
            cost += ca.mtimes([p_err.T, self.Q, p_err])
            cost += ca.mtimes([v_k.T, self.R_v, v_k])
            cost += ca.mtimes([u_k.T, self.R_u, u_k])

            # 2. Dynamics (Double Integrator)
            x_next = x_k + self.dt * ca.vertcat(v_k, u_k)
            self.opti.subject_to(self.X[:, k+1] == x_next)

            # 3. Constraints
            # Max horizontal speed: vx^2 + vy^2 <= v_xy_max^2
            self.opti.subject_to(v_k[0]**2 + v_k[1]**2 <= self.v_xy_max**2)
            
            # Max vertical speed: |vz| <= v_z_max
            self.opti.subject_to(self.opti.bounded(-self.v_z_max, v_k[2], self.v_z_max))
            
            # Max acceleration: ax^2 + ay^2 + az^2 <= a_max^2
            self.opti.subject_to(u_k[0]**2 + u_k[1]**2 + u_k[2]**2 <= self.a_max**2)

            # Obstacle Avoidance Constraint: ||p_uav - p_obs||^2 >= (r_safe + r_margin)^2
            dist_sq = (p_k[0] - self.p_obs[0])**2 + (p_k[1] - self.p_obs[1])**2 + (p_k[2] - self.p_obs[2])**2
            self.opti.subject_to(dist_sq >= (self.r_safe + self.r_margin)**2)

        # Terminal cost
        p_N = self.X[0:3, self.N]
        p_err_N = p_N - self.p_target[:, self.N-1] # Approx using last target node
        cost += ca.mtimes([p_err_N.T, self.Q, p_err_N])

        self.opti.minimize(cost)

        # Solver Settings (IPOPT in silent mode)
        p_opts = {"expand": True}
        s_opts = {"max_iter": 100, "print_level": 0, "sb": "yes"}
        self.opti.solver("ipopt", p_opts, s_opts)

    def solve(self, current_state, target_trajectory, obstacle_pos):
        """
        Solves the MPC optimization problem.
        :param current_state: np.array of size (6,)
        :param target_trajectory: np.array of size (3, N)
        :param obstacle_pos: np.array of size (3,)
        :return: Optimal control u_opt for the first step, and the full state trajectory
        """
        self.opti.set_value(self.x0, current_state)
        self.opti.set_value(self.p_target, target_trajectory)
        self.opti.set_value(self.p_obs, obstacle_pos)

        # Provide an initial guess to speed up
        self.opti.set_initial(self.X, np.tile(current_state, (self.N+1, 1)).T)
        self.opti.set_initial(self.U, np.zeros((self.nu, self.N)))

        try:
            sol = self.opti.solve()
            return sol.value(self.U[:, 0]), sol.value(self.X)
        except Exception as e:
            print("MPC solve failed:", e)
            return self.opti.debug.value(self.U[:, 0]), self.opti.debug.value(self.X)

if __name__ == "__main__":
    # Basic testing of the solver
    solver = MPCSolver()
    x_init = np.array([0, 0, 0, 0, 0, 0])
    target_traj = np.tile(np.array([[5], [5], [5]]), (1, 20))
    obs_pos = np.array([2.5, 2.5, 2.5])
    
    u_opt, x_opt = solver.solve(x_init, target_traj, obs_pos)
    print("Optimal Control Input (first step):", u_opt)
