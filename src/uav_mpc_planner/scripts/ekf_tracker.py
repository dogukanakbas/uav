import numpy as np

class EKFTracker:
    def __init__(self, dt=0.05):
        """
        Extended Kalman Filter for 3D Target Tracking.
        State: x = [px, py, pz, vx, vy, vz]^T
        """
        self.dt = dt
        self.x = np.zeros((6, 1)) # State vector
        
        # State covariance matrix (P)
        self.P = np.eye(6) * 10.0
        
        # Process noise covariance (Q)
        # Assuming process noise is primarily due to unknown acceleration
        sigma_a = 0.5 
        self.Q = np.array([
            [0.25*dt**4, 0, 0, 0.5*dt**3, 0, 0],
            [0, 0.25*dt**4, 0, 0, 0.5*dt**3, 0],
            [0, 0, 0.25*dt**4, 0, 0, 0.5*dt**3],
            [0.5*dt**3, 0, 0, dt**2, 0, 0],
            [0, 0.5*dt**3, 0, 0, dt**2, 0],
            [0, 0, 0.5*dt**3, 0, 0, dt**2]
        ]) * (sigma_a**2)
        
        # Observation matrix (H)
        # We only measure the 3D position [px, py, pz]
        self.H = np.zeros((3, 6))
        self.H[0, 0] = 1.0
        self.H[1, 1] = 1.0
        self.H[2, 2] = 1.0
        
        # Measurement noise covariance (R)
        # Assuming camera depth estimation has higher noise than x, y
        self.R = np.diag([0.1, 0.1, 0.5])
        
        # State transition matrix (Constant Velocity model - F)
        self.F = np.eye(6)
        self.F[0, 3] = self.dt
        self.F[1, 4] = self.dt
        self.F[2, 5] = self.dt

    def predict(self, dt=None):
        """
        Predicts the next state and covariance.
        """
        if dt is not None:
            self.dt = dt
            self.F[0, 3] = self.dt
            self.F[1, 4] = self.dt
            self.F[2, 5] = self.dt
            
        # x_k|k-1 = F * x_k-1|k-1
        self.x = np.dot(self.F, self.x)
        
        # P_k|k-1 = F * P_k-1|k-1 * F^T + Q
        self.P = np.dot(np.dot(self.F, self.P), self.F.T) + self.Q
        return self.x

    def update(self, z_meas):
        """
        Updates the state with a new measurement.
        z_meas: np.array of shape (3,) or (3, 1) -> [px, py, pz]
        """
        z = np.array(z_meas).reshape(3, 1)
        
        # Innovation: y = z - H * x
        y = z - np.dot(self.H, self.x)
        
        # Innovation covariance: S = H * P * H^T + R
        S = np.dot(np.dot(self.H, self.P), self.H.T) + self.R
        
        # Kalman Gain: K = P * H^T * S^-1
        K = np.dot(np.dot(self.P, self.H.T), np.linalg.inv(S))
        
        # A posteriori state estimate: x = x + K * y
        self.x = self.x + np.dot(K, y)
        
        # A posteriori covariance estimate: P = (I - K * H) * P
        I = np.eye(6)
        self.P = np.dot(I - np.dot(K, self.H), self.P)
        return self.x

    def get_predicted_future_trajectory(self, N, dt=0.05):
        """
        Predicts N steps into the future for NMPC trajectory tracking.
        Returns: np.array of shape (3, N) containing future [px, py, pz]
        """
        future_traj = np.zeros((3, N))
        x_sim = np.copy(self.x)
        
        F_sim = np.eye(6)
        F_sim[0, 3] = dt
        F_sim[1, 4] = dt
        F_sim[2, 5] = dt
        
        for i in range(N):
            x_sim = np.dot(F_sim, x_sim)
            future_traj[:, i] = x_sim[0:3, 0]
            
        return future_traj

if __name__ == "__main__":
    # Test tracking logic
    tracker = EKFTracker(dt=0.05)
    
    print("Initial State:", tracker.x.ravel())
    # Mock Measurement sequence
    measurements = [
        [1.0, 0.0, 5.0],
        [1.1, 0.1, 4.9],
        [1.2, 0.2, 4.8]
    ]
    
    for z in measurements:
        tracker.predict()
        tracker.update(z)
        
    print("Estimated State after 3 updates:", tracker.x.ravel())
    
    future = tracker.get_predicted_future_trajectory(N=20, dt=0.05)
    print("Future trajectory step 20:", future[:, -1])
