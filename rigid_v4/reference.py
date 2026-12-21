import numpy as np
from manus_pivla_retarget import Reference,Q0
class StableReference(Reference):
    def solve(self, points):
        # NLopt enforces exact bounds on the seven unused Franka joints.
        seed = np.asarray(self.state.qpos_last, dtype=np.float64).copy()
        seed = np.clip(seed, self.opt.opt.get_lower_bounds(), self.opt.opt.get_upper_bounds())
        seed[:7] = Q0[:7]
        self.state.qpos_last = seed
        out = super().solve(points)
        self.state.qpos_last = self.state.qpos_last.astype(np.float64)
        self.state.qpos_last[:7] = Q0[:7]
        return out
