"""Check whether a 6-joint layout gives the tool full 6-DOF freedom, and how usable it is.

Method: product-of-exponentials kinematics, numeric Jacobian rank, and numeric inverse kinematics
(damped least squares, many start points) for two task sets:
  A. top-down grasp on the table: tool points straight down, tool yaw 0..165 deg
  B. random tool orientations at one point in the middle of the workspace
A solution counts only if every joint is inside +-170 deg and the elbow and wrist stay above the table.

Run: python3 calc/dof_check.py
"""
import numpy as np

rng = np.random.default_rng(1)
D1, A2, A3, D6, D5 = 0.120, 0.206, 0.206, 0.088, 0.055   # m; reach 500 mm
LIM = np.radians(170)
X, Y, Z = np.eye(3)


def layouts():
    w = A2 + A3
    base = [(Z, [0, 0, 0]), (Y, [0, 0, D1])]
    L = {
        "UR": base + [(Y, [A2, 0, D1]), (Y, [w, 0, D1]), (-Z, [w, 0, D1]), (X, [w, 0, D1 + D5])],
        "CRX": base + [(Y, [A2, 0, D1]), (X, [A2, 0, D1]), (Y, [w, 0, D1]), (X, [w, 0, D1])],
        "SRS-6 (upper-arm roll)": base + [(X, [0, 0, D1]), (Y, [A2, 0, D1]), (Y, [w, 0, D1]), (X, [w, 0, D1])],
        "2-roll (upper-arm + forearm roll)": base + [(X, [0, 0, D1]), (Y, [A2, 0, D1]), (X, [A2, 0, D1]), (Y, [w, 0, D1])],
    }
    flange = {"UR": [w + D6, 0, D1 + D5]}
    out = {}
    for k, axes in L.items():
        M = np.eye(4)
        M[:3, 3] = flange.get(k, [w + D6, 0, D1])
        S = [np.r_[np.array(a, float), -np.cross(a, np.array(q, float))] for a, q in axes]
        pts = [np.array(q, float) for _, q in axes]
        out[k] = (S, M, pts)
    return out


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp6(s, th):
    w, v = s[:3], s[3:]
    W = skew(w)
    R = np.eye(3) + np.sin(th) * W + (1 - np.cos(th)) * W @ W
    p = (np.eye(3) * th + (1 - np.cos(th)) * W + (th - np.sin(th)) * W @ W) @ v
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def adj(T):
    R, p = T[:3, :3], T[:3, 3]
    A = np.zeros((6, 6)); A[:3, :3] = R; A[3:, 3:] = R; A[3:, :3] = skew(p) @ R
    return A


def fk(S, M, th):
    T = np.eye(4); Js = []
    for s, t in zip(S, th):
        Js.append(adj(T) @ s)
        T = T @ exp6(s, t)
    return T @ M, np.array(Js).T, T


def joint_points(S, pts, th):
    """World positions of each joint centre (for the table check)."""
    T = np.eye(4); out = []
    for s, q, t in zip(S, pts, th):
        out.append((T @ np.r_[q, 1])[:3])
        T = T @ exp6(s, t)
    return out


def log_rot(R):
    c = np.clip((np.trace(R) - 1) / 2, -1, 1); a = np.arccos(c)
    if a < 1e-9:
        return np.zeros(3)
    if np.pi - a < 1e-6:
        k = np.argmax(np.diag(R)); v = np.sqrt((R[k, k] + 1) / 2) * np.eye(3)[k]
        return a * v / np.linalg.norm(v)
    return a / (2 * np.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def ik(S, M, pts, Tgoal, seeds=40):
    for _ in range(seeds):
        th = rng.uniform(-np.pi, np.pi, 6)
        for _ in range(200):
            T, J, _ = fk(S, M, th)
            e_w = log_rot(Tgoal[:3, :3] @ T[:3, :3].T)           # space-frame rotation error
            e_p = Tgoal[:3, 3] - T[:3, 3]
            # space Jacobian gives twist (w, v_at_origin); convert to point velocity at flange
            Jp = J[3:] - skew(T[:3, 3]) @ J[:3]
            Jt = np.vstack([J[:3], Jp])
            e = np.r_[e_w, e_p * 4]
            Jt[3:] *= 4
            if np.linalg.norm(e_w) < 1e-4 and np.linalg.norm(e_p) < 1e-4:
                th = (th + np.pi) % (2 * np.pi) - np.pi
                ok = np.all(np.abs(th) <= LIM)
                above = all(p[2] > 0.02 for p in joint_points(S, pts, th)[2:])
                if ok and above:
                    return th
                break
            lam = 0.05
            th = th + Jt.T @ np.linalg.solve(Jt @ Jt.T + lam ** 2 * np.eye(6), e)
    return None


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def pose(R, p):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p; return T


def rand_rot():
    q = rng.normal(size=4); q /= np.linalg.norm(q); w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


if __name__ == "__main__":
    # tool points down: tool x-axis (approach) -> -Z
    DOWN = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)   # maps +x to -z
    for name, (S, M, pts) in layouts().items():
        ranks = [np.linalg.matrix_rank(fk(S, M, rng.uniform(-np.pi, np.pi, 6))[1], tol=1e-6) for _ in range(200)]
        straight = np.zeros(6); straight[1] = -0.3
        r_straight = np.linalg.matrix_rank(fk(S, M, straight)[1], tol=1e-6)
        a_ok = a_n = 0
        for r in (0.20, 0.30, 0.40):
            for yaw in np.radians(np.arange(0, 180, 15)):
                T = pose(rot_z(yaw) @ DOWN, [r, 0, 0.06])
                a_n += 1; a_ok += ik(S, M, pts, T) is not None
        b_ok = b_n = 0
        for _ in range(60):
            T = pose(rand_rot(), [0.28, 0.05, 0.20])
            b_n += 1; b_ok += ik(S, M, pts, T) is not None
        print(f"{name:36} rank(random) min {min(ranks)} max {max(ranks)} | rank(elbow straight) {r_straight} | "
              f"top-down grasps {a_ok}/{a_n} | random orientations {b_ok}/{b_n}")
