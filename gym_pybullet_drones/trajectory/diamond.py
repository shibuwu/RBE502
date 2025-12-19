import numpy as np

def diamond(t, tfinal=6.0):
    """
    Diamond-shaped trajectory:

    - X: moves forward from 0 -> ux with constant velocity up to t_flat,
         then smoothly decelerates to 0 velocity at tfinal using a 5th-order
         polynomial (continuous x, vx, ax).
    - Y,Z: follow a diamond in the y-z plane using 5th-order polynomials
           with zero velocity and acceleration at segment endpoints.

    Waypoints in (y,z):
        (0,0) -> (u,u) -> (0,2u) -> (-u,u) -> (0,0)
    """

    # ---------- geometry & timing ----------
    u  = 1.0 / np.sqrt(2.0)   # ~0.707
    ux = 1.0                  # final x position

    waypoints = np.array([
        [0.0, 0.0],      # p0
        [u,   u],        # p1
        [0.0, 2*u],      # p2
        [-u,  u],        # p3
        [0.0, 0.0]       # p4
    ])

    n_segs = 4
    t_seg  = tfinal / n_segs

    # ---------- precompute stuff once ----------
    if not hasattr(diamond, "_precomputed"):
        # Basis and scalar 5th-order solver
        def basis_matrix(t_val, degree=5):
            """M(t) such that [p, v, a]^T = M(t) * coeffs."""
            M = np.zeros((3, degree + 1))
            # position
            for j in range(degree + 1):
                M[0, j] = t_val**j
            # velocity
            for j in range(1, degree + 1):
                M[1, j] = j * t_val**(j - 1)
            # acceleration
            for j in range(2, degree + 1):
                M[2, j] = j * (j - 1) * t_val**(j - 2)
            return M

        def solve_poly_scalar(p0, v0, a0, pf, vf, af, T):
            """5th-order scalar polynomial with p,v,a at t=0 and t=T."""
            M0 = basis_matrix(0.0)
            MT = basis_matrix(T)
            A  = np.vstack((M0, MT))             # 6x6
            b  = np.array([p0, v0, a0, pf, vf, af], float)
            return np.linalg.solve(A, b)

        # ---- y,z quintic segments ----
        coeffs_y = []
        coeffs_z = []
        for seg in range(n_segs):
            p_start = waypoints[seg]
            p_end   = waypoints[seg + 1]

            p0_y, p0_z = p_start
            pf_y, pf_z = p_end

            # zero vel/acc at both ends of each segment
            v0 = vf = 0.0
            a0 = af = 0.0

            cy = solve_poly_scalar(p0_y, v0, a0, pf_y, vf, af, T=t_seg)
            cz = solve_poly_scalar(p0_z, v0, a0, pf_z, vf, af, T=t_seg)
            coeffs_y.append(cy)
            coeffs_z.append(cz)

        # ---- x: constant vx then smooth quintic tail ----
        v_const = ux / tfinal
        t_flat  = 4.0                     # time until which vx is constant
        t_tail  = tfinal - t_flat         # duration of decel phase

        x_flat = v_const * t_flat         # x position at start of tail

        # 5th-order over [0, t_tail]:
        #   tau=0:   x=x_flat, vx=v_const, ax=0
        #   tau=T:   x=ux,     vx=0,       ax=0
        x_tail_coeffs = solve_poly_scalar(
            p0=x_flat, v0=v_const, a0=0.0,
            pf=ux,     vf=0.0,     af=0.0,
            T=t_tail
        )

        diamond._precomputed = {
            "basis_matrix": basis_matrix,
            "coeffs_y": coeffs_y,
            "coeffs_z": coeffs_z,
            "ux": ux,
            "tfinal": tfinal,
            "t_seg": t_seg,
            "n_segs": n_segs,
            "waypoints": waypoints,
            "t_flat": t_flat,
            "t_tail": t_tail,
            "v_const": v_const,
            "x_tail_coeffs": x_tail_coeffs,
        }

    # ---------- pull cached ----------
    cache         = diamond._precomputed
    basis_matrix  = cache["basis_matrix"]
    coeffs_y      = cache["coeffs_y"]
    coeffs_z      = cache["coeffs_z"]
    ux            = cache["ux"]
    tfinal        = cache["tfinal"]
    t_seg         = cache["t_seg"]
    n_segs        = cache["n_segs"]
    waypoints     = cache["waypoints"]
    t_flat        = cache["t_flat"]
    t_tail        = cache["t_tail"]
    v_const       = cache["v_const"]
    x_tail_coeffs = cache["x_tail_coeffs"]

    def eval_axis(coeffs, tau):
        M = basis_matrix(tau)
        p, v, a = M @ coeffs
        return p, v, a

    # ---------- clamp time ----------
    if t <= 0.0:
        t_eval = 0.0
    elif t >= tfinal:
        t_eval = tfinal
    else:
        t_eval = t

    # ---------- X: constant vx then quintic tail ----------
    if t_eval <= t_flat:
        x  = v_const * t_eval
        vx = v_const
        ax = 0.0
    elif t_eval < tfinal:
        tau = t_eval - t_flat           # in [0, t_tail]
        x, vx, ax = eval_axis(x_tail_coeffs, tau)
    else:
        x, vx, ax = ux, 0.0, 0.0

    # ---------- Y,Z: diamond in y-z plane ----------
    if t_eval >= tfinal:
        y, z = waypoints[-1]
        vy = vz = ay = az = 0.0
    else:
        seg = int(t_eval / t_seg)
        if seg >= n_segs:
            seg = n_segs - 1
        t_local = t_eval - seg * t_seg

        cy = coeffs_y[seg]
        cz = coeffs_z[seg]
        y, vy, ay = eval_axis(cy, t_local)
        z, vz, az = eval_axis(cz, t_local)

    pos = np.array([x,  y,  z ], dtype=float)
    vel = np.array([vx, vy, vz], dtype=float)
    acc = np.array([ax, ay, az], dtype=float)

    desired_state = {
        "pos":   pos,
        "vel":   vel,
        "acc":   acc,
        "jerk":  np.array([0.0, 0.0, 0.0]),
        "yaw":   0.0,
        "yawdot": 0.0,
    }
    return desired_state
