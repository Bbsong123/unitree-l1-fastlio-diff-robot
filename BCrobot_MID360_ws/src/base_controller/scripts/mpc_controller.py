import numpy as np
import math
import osqp
from scipy import sparse

class MPCController:
    """用有限时域 QP 追踪位置和航向，输出第一步底盘速度。"""

    def __init__(self, dt_s, horizon_steps, max_linear_speed_mps, max_angular_speed_radps):
        """保存由调用者传入的控制周期、预测步数和底盘限值。
        """
        self.dt_s = dt_s
        self.horizon_steps = horizon_steps
        self.max_linear_speed_mps = max_linear_speed_mps
        self.max_angular_speed_radps = max_angular_speed_radps
        self.A = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1]])
        self.B = np.array([[self.dt_s, 0, 0], [0, self.dt_s, 0], [0, 0, self.dt_s]])
        # 试车初值：提高路径帧 X、Y 位置跟踪权重，减弱小幅航向变化引起的转向。
        self.Q = np.diag([4.0, 4.0, 0.4])  # 状态误差顺序：x、y（m）、yaw（rad）
        self.R = np.diag([1.0, 1.0, 1.0])  # 控制量顺序：vx、vy（m/s）、wz（rad/s）

    def solve(self, initial_pose, reference_poses):
        """initial_pose 为 (x, y, yaw)，reference_poses 为 N 个同顺序的参考三元组。

        输入来自跟踪器，位置以米计，航向绕 +Z 逆时针为正、以弧度计。两者共用
        固定在本轮起点的底盘帧，参考从第 1 个预测步开始，按控制步长排列。
        成功返回该帧的首步速度 (vx, vy, wz)，单位 m/s、m/s、rad/s，供填入 Twist。
        求解不成功返回 None，不修改输入或发布消息。
        """
        state_dim = self.A.shape[0]
        control_dim = self.B.shape[1]
        N = self.horizon_steps
        powers = [np.eye(state_dim)]
        for _ in range(N):
            powers.append(self.A @ powers[-1])
        F = np.vstack(powers[1:])
        blocks = [power @ self.B for power in powers[:-1]]
        zero = np.zeros_like(self.B)
        M_t = []
        for i in range(N):
            row = blocks[:i + 1][::-1]
            M_t.append(row + [zero] * (N - len(row)))
        M = np.block(M_t)
        Q_bar = np.kron(np.eye(N), self.Q)
        R_bar = np.kron(np.eye(N), self.R)
        x_k = np.asarray(initial_pose)
        reference = np.array(reference_poses, dtype=float)
        reference[:, 2] = np.unwrap(np.r_[x_k[2], reference[:, 2]])[1:]
        X_ref = reference.ravel()
        d = F @ x_k - X_ref
        P = 2 * (M.T @ Q_bar @ M + R_bar)
        q = 2 * (M.T @ Q_bar @ d)
        u = np.tile([self.max_linear_speed_mps / math.sqrt(2), self.max_linear_speed_mps / math.sqrt(2), self.max_angular_speed_radps], N)
        l = -u
        A_qp = np.eye(N*control_dim)
        P_osqp = sparse.csc_matrix(P)     # 转换存储格式
        A_osqp = sparse.csc_matrix(A_qp)
        solver = osqp.OSQP()
        solver.setup(P_osqp, q, A_osqp, l, u, verbose=False)
        result = solver.solve()
        if result.info.status_val != 1:  # OSQP_SOLVED
            return None
        return tuple(float(v) for v in result.x[:control_dim])
