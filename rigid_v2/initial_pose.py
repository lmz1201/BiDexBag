"""Offline initial pose search for the native UR5+LEAP apple/bag model.

Wrist position = matching hand-base origins; wrist rotation = anatomical
forward/left/up in kinematics. Neither native q sign convention nor wrist sites
from the original MANUS scene are copied into this scene.
"""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


ARM = (slice(0, 6), slice(22, 28))
LINKS = ("shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link",
         "wrist_2_link", "wrist_3_link")


def flat_fingers(kin, q):
    """Keep thumb open without crossing inward; close gaps between long fingers."""
    q = np.asarray(q, dtype=float).copy()
    for first, sign in ((6, 1.), (28, -1.)):
        # Right and left native flexion/abduction signs are opposite in this scene.
        # Close the index and ring toward the middle without flexing at the DIP.
        q[first:first+16] = 0
        q[first] = sign * .14
        q[first+8] = -sign * .14
        q[first+12] = sign * .8
    return np.clip(q, kin.limits[:, 0], kin.limits[:, 1])


def joint_mirror_errors(kin):
    """Errors (m) between actual corresponding centers at the last FK."""
    ref = np.array([1., -1., 1.])
    return np.array([np.linalg.norm(kin.body("arm_1_" + name)[0]
                                    - ref * kin.body("arm_0_" + name)[0])
                     for name in LINKS])


def candidate_poses(kin, seed, span):
    """Yield candidate q of palms-down pose matched to measured span in metres.

    Caller must check full-model endpoint and interpolation collisions. The
    fixed wrist targets come first; actual link-center symmetry is a ranking
    criterion, not a claim of exact symmetry of this asymmetric CAD assembly.
    """
    seed = np.asarray(seed, dtype=float)
    span = float(span)
    if seed.shape != (44,) or not np.isfinite(seed).all() or not np.isfinite(span) or not .08 <= span <= 1.08:
        return
    q_base = flat_fingers(kin, seed)
    kin.fk(q_base)
    mid = (kin.pose(0)[:3, 3]+kin.pose(1)[:3, 3])/2
    # Match span exactly at a prepared height and permit an alternative forward/
    # height choice if an obstacle rules out the nominal location.
    nominal = (.51, 1.53)
    starts = ([nominal, (float(mid[0]), float(mid[2]))] if mid[0] > .68
              else [(float(mid[0]), float(mid[2])), nominal])
    starts += [(.56, 1.34), (.48, 1.37),
              (.39, 1.41), (.52, 1.46), (.63, 1.42), (.43, 1.50),
              (.62, 1.56), (.35, 1.50)]
    previous = [seed[sl].copy() for sl in ARM]
    for x, z in starts:
        solutions = []
        for i, sl in enumerate(ARM):
            goal = np.array([x, (-.5 if i == 0 else .5)*span, z])
            limits = kin.limits[sl]
            lo, hi = limits[:, 0]+.003, limits[:, 1]-.003
            working = q_base.copy()

            def residual(a):
                working[sl] = a
                kin.fk(working)
                t = kin.pose(i)
                return np.r_[t[:3,3]-goal, .29*Rotation.from_matrix(t[:3,:3]).as_rotvec()]

            direction = 1 if i == 0 else -1
            kicks = ([0,0,0,0,0,0], [.4,.35,-.45,.1,.3,.5],
                     [-.5,-.25,.45,-.45,-.35,-.6],
                     [0,1.2,-1.4,0,0,0], [0,-1.2,1.4,0,0,0],
                     [1.,0,0,0,-1.,1.2], [-1.,0,0,0,1.,-1.2])
            options = []
            for seed_i, bias in enumerate((previous[i], *[seed[sl]+direction*np.array(k) for k in kicks])):
                a = np.clip(bias, lo+1e-6, hi-1e-6)
                res = least_squares(residual, a, bounds=(lo, hi),
                                    max_nfev=48, ftol=2e-6, xtol=2e-7, gtol=2e-8)
                e = residual(res.x)
                # Also reject near-elbow/wrist degeneracy via full spatial Jacobian
                # singular value rather than using analytic angles belonging to old URDF.
                if np.linalg.norm(e[:3]) > .0018 or np.linalg.norm(e[3:]/.29) > np.deg2rad(.7):
                    continue
                jac_min = np.linalg.svd(res.jac, compute_uv=False)[-1]
                if jac_min < .017:
                    continue
                if not any(np.linalg.norm(res.x - p) < .04 for p in options):
                    options.append(res.x.copy())
                if seed_i == 0 and options and np.linalg.norm(options[0]-seed[sl]) < 1.6:
                    # A nearby branch is a good fast first attempt; still collect
                    # a few different branch seeds for collisions.
                    continue
                if len(options) >= 2 or (options and seed_i >= 3):
                    break
            if not options:
                break
            previous[i] = options[0]
            solutions.append(options)
        if len(solutions) < 2:
            continue
        candidates = []
        for right in solutions[0]:
            for left in solutions[1]:
                q = q_base.copy()
                q[ARM[0]], q[ARM[1]] = right, left
                kin.fk(q)
                err = joint_mirror_errors(kin)
                score = 10*np.max(err[:3]) + 4*np.max(err[3:]) + .04*np.linalg.norm(q - seed)
                candidates.append((score, q))
        for _, q in sorted(candidates, key=lambda p: p[0]):
            yield q
