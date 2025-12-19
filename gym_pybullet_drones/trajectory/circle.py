import numpy as np

import numpy as np

def circle(t):
    """
    Smooth line-circle-line trajectory with C^2 continuity.

    Geometry:
      Phase 1 (0–5 s): straight line r0 -> r1
      Phase 2 (5–10 s): circle of radius R at z = z_d
      Phase 3 (10–15 s): straight line r1 -> r0

    Smoothing:
      - Lines are parameterized by a scalar quintic s(t) with
        s(0)=0, s(T)=1, sdot(0)=sdot(T)=0, sddot(0)=sddot(T)=0.
      - Circle angle θ(t) is also a quintic with
        θ(0)=0, θ(T2)=2π, θdot(0)=θdot(T2)=0, θddot(0)=θddot(T2)=0.
      => position, velocity, acceleration are continuous at t=5,10.
    """

    # --- geometry parameters ---
    R   = 1.0
    z_d = 1.0
    r0  = np.array([0.0, 0.0, 0.0])
    r1  = np.array([1.0, 0.0, z_d])

    t1, t2, t3 = 5.0, 11.0, 16.0
    T1 = t1 - 0.0   # 5 s
    T2 = t2 - t1    # 5 s (circle duration)
    T3 = t3 - t2    # 5 s

    # --- precompute scalar polynomials once ---
    if not hasattr(circle, "_precomputed"):
        def basis_matrix(t_val, degree=5):
            """M(t) such that [p, v, a]^T = M(t) a."""
            M = np.zeros((3, degree + 1))
            for j in range(degree + 1):
                M[0, j] = t_val**j
            for j in range(1, degree + 1):
                M[1, j] = j * t_val**(j - 1)
            for j in range(2, degree + 1):
                M[2, j] = j * (j - 1) * t_val**(j - 2)
            return M

        def solve_poly_scalar(p0, v0, a0, pf, vf, af, T):
            """5th-order scalar polynomial coefficients for given boundary conds."""
            t0, tf = 0.0, T
            M0 = basis_matrix(t0)
            Mf = basis_matrix(tf)
            A  = np.vstack((M0, Mf))      # 6x6
            b  = np.array([p0, v0, a0, pf, vf, af], dtype=float)
            return np.linalg.solve(A, b)  # (6,)

        # Lines: s(t) from 0->1 with zero vel/acc at ends
        s1_coeffs = solve_poly_scalar(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, T1)
        s3_coeffs = solve_poly_scalar(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, T3)

        # Circle: θ(t) from 0 -> 2π with zero vel/acc at ends
        theta_coeffs = solve_poly_scalar(
            0.0,             # θ(0)
            0.0,             # θdot(0)
            0.0,             # θddot(0)
            2.0 * np.pi,     # θ(T2)
            0.0,             # θdot(T2)
            0.0,             # θddot(T2)
            T2
        )

        circle._precomputed = {
            "basis_matrix": basis_matrix,
            "s1": s1_coeffs,
            "s3": s3_coeffs,
            "theta": theta_coeffs,
            "R": R,
            "z_d": z_d,
            "r0": r0,
            "r1": r1,
            "t1": t1,
            "t2": t2,
            "t3": t3,
        }

    cache        = circle._precomputed
    basis_matrix = cache["basis_matrix"]
    s1_coeffs    = cache["s1"]
    s3_coeffs    = cache["s3"]
    theta_coeffs = cache["theta"]
    R            = cache["R"]
    z_d          = cache["z_d"]
    r0           = cache["r0"]
    r1           = cache["r1"]
    t1           = cache["t1"]
    t2           = cache["t2"]
    t3           = cache["t3"]

    def eval_scalar(coeffs, tau):
        M = basis_matrix(tau)
        p, v, a = M @ coeffs
        return p, v, a

    # --- evaluate appropriate phase ---
    if t <= 0.0:
        pos = r0
        vel = np.zeros(3)
        acc = np.zeros(3)

    elif t <= t1:
        # Phase 1: straight line r0 -> r1 (via scalar s(t))
        tau = t          # in [0, T1]
        s, sdot, sddot = eval_scalar(s1_coeffs, tau)
        d = r1 - r0
        pos = r0 + s * d
        vel = sdot * d
        acc = sddot * d

    elif t <= t2:
        # Phase 2: circle with θ(t) quintic
        tau = t - t1     # in [0, T2]
        theta, thetadot, thetaddot = eval_scalar(theta_coeffs, tau)

        # position
        x = R * np.cos(theta)
        y = R * np.sin(theta)
        z = z_d

        # velocity: chain rule
        vx = -R * np.sin(theta) * thetadot
        vy =  R * np.cos(theta) * thetadot
        vz = 0.0

        # acceleration: second derivative
        ax = -R * np.cos(theta) * thetadot**2 - R * np.sin(theta) * thetaddot
        ay = -R * np.sin(theta) * thetadot**2 + R * np.cos(theta) * thetaddot
        az = 0.0

        pos = np.array([x, y, z])
        vel = np.array([vx, vy, vz])
        acc = np.array([ax, ay, az])

    elif t <= t3:
        # Phase 3: straight line r1 -> r0 (via scalar s_r(t))
        tau = t - t2     # in [0, T3]
        s, sdot, sddot = eval_scalar(s3_coeffs, tau)
        d = r0 - r1
        pos = r1 + s * d
        vel = sdot * d
        acc = sddot * d

    else:
        # Hold hover after completion
        pos = r0
        vel = np.zeros(3)
        acc = np.zeros(3)

    desired_state = {
        "pos":    pos,
        "vel":    vel,
        "acc":    acc,
        "jerk":   np.array([0.0, 0.0, 0.0]),
        "yaw":    0.0,
        "yawdot": 0.0,
    }
    return desired_state
