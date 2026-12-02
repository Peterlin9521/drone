"""Follow-me MPC (translation only), ENU world frame.
Drone: velocity command -> first-order lag -> velocity -> position
Target: constant velocity over the horizon
Goal: keep distance d along reference direction, never closer than d_min (soft).

The QP structure (sparsity of P and A) never changes, so OSQP is set up once in __init__.
Each solve only updates q, the bounds, and the min-distance row coefficients (n0),
and warm-starts from the previous solution. Same problem as the original version,
several times faster on ARM.

Solver accuracy: polishing off and eps = 1e-3 by default. When the min-distance
constraint is active this cuts ADMM iterations (p99 ~325 -> ~75) and the p99 step
time ~3x; commands differ from the tight setting by < 0.06 m/s, closest distance
unchanged in the offline test. Pass polish=True, eps=1e-4 for the old behaviour.
"""
import numpy as np
import scipy.sparse as sp
import osqp


class FollowMPC:
    def __init__(self, N=20, dt=0.1, tau=0.35, vmax=2.0, q_pos=4.0, q_vel=0.5,
                 r_du=2.0, w_slack=500.0, polish=False, eps=1e-3):
        self.polish, self.eps = polish, eps
        self.N, self.dt, self.vmax = N, dt, vmax
        a = dt / tau
        self.A = np.array([[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1 - a, 0], [0, 0, 0, 1 - a]])
        self.B = np.array([[0, 0], [0, 0], [a, 0], [0, a]])
        self.q_pos, self.q_vel, self.r_du, self.w_slack = q_pos, q_vel, r_du, w_slack
        self.nX, self.nU = (N + 1) * 4, N * 2
        self.nz = self.nX + self.nU + N
        self._build()

    def _ix(self, k): return 4 * k
    def _iu(self, k): return self.nX + 2 * k
    def _is(self, k): return self.nX + self.nU + k

    # ---------- one-time setup ----------
    def _build(self):
        N = self.N
        # P: constant (weights only)
        Pd = np.zeros(self.nz); Poff = {}
        for k in range(1, N + 1):
            i = self._ix(k); Pd[i:i + 2] += 2 * self.q_pos; Pd[i + 2:i + 4] += 2 * self.q_vel
        for k in range(N):
            i = self._iu(k); Pd[i:i + 2] += 2 * self.r_du
            if k > 0:
                j = self._iu(k - 1); Pd[j:j + 2] += 2 * self.r_du
                for c in range(2):
                    Poff[(j + c, i + c)] = Poff.get((j + c, i + c), 0) - 2 * self.r_du
        rows = list(range(self.nz)) + [a for a, b in Poff] + [b for a, b in Poff]
        cols = list(range(self.nz)) + [b for a, b in Poff] + [a for a, b in Poff]
        vals = list(Pd) + list(Poff.values()) + list(Poff.values())
        P = sp.triu(sp.csc_matrix((vals, (rows, cols)), shape=(self.nz, self.nz)), format='csc')

        # A: fixed sparsity; only the min-distance rows' n0 coefficients change per solve
        Ar, Ac, Av = [], [], []
        self.n_dist_idx = []            # entry indices holding n0[0], n0[1] for each k
        r = 0
        def add(entries):
            nonlocal r
            for c, v in entries:
                Ar.append(r); Ac.append(c); Av.append(v)
            r += 1
        for c in range(4):
            add([(self._ix(0) + c, 1.0)])
        for k in range(N):
            for c in range(4):
                e = [(self._ix(k + 1) + c, -1.0)]
                e += [(self._ix(k) + j, self.A[c, j]) for j in range(4) if self.A[c, j] != 0]
                e += [(self._iu(k) + j, self.B[c, j]) for j in range(2) if self.B[c, j] != 0]
                add(e)
        for k in range(N):
            for c in range(2):
                add([(self._iu(k) + c, 1.0)])
        self.row_dist = []
        for k in range(N):
            i = self._ix(k + 1)
            self.n_dist_idx.append((len(Av), len(Av) + 1)); self.row_dist.append(r)
            add([(i, 1.0), (i + 1, 1.0), (self._is(k), 1.0)])     # placeholder n0 = (1, 1)
            add([(self._is(k), 1.0)])
        self.m_rows = r
        self.Av = np.array(Av, float)
        # map entry order -> CSC data order (so Ax can be updated in place)
        ids = sp.csc_matrix((np.arange(1, len(Av) + 1, dtype=float), (Ar, Ac)), shape=(r, self.nz))
        self.perm = ids.data.astype(int) - 1
        A = sp.csc_matrix((self.Av[self.perm], ids.indices, ids.indptr), shape=(r, self.nz))
        self.n_dist_idx = np.array(self.n_dist_idx)

        # constant parts of q and bounds
        self.q0 = np.zeros(self.nz); self.q0[self.nX + self.nU:] = self.w_slack
        lo = np.zeros(r); hi = np.zeros(r)
        base = 4 + 4 * N
        lo[base:base + 2 * N] = -self.vmax; hi[base:base + 2 * N] = self.vmax
        hi[base + 2 * N:] = np.inf                                   # distance + slack rows: [.., inf)
        self.lo0, self.hi0 = lo, hi
        self.row_dist = np.array(self.row_dist)

        self.m = osqp.OSQP()
        kw = dict(verbose=False, eps_abs=self.eps, eps_rel=self.eps, max_iter=4000, warm_starting=True)
        try:
            self.m.setup(P, self.q0.copy(), A, lo, hi, polishing=self.polish, **kw)
        except TypeError:
            self.m.setup(P, self.q0.copy(), A, lo, hi, polish=self.polish, **kw)
        self._xidx = np.array([self._ix(k) for k in range(N + 1)])

    # ---------- per-step solve ----------
    def solve(self, p0, v0, u_prev, t0, vt, d, d_min, n_ref=None):
        N, dt = self.N, self.dt
        p0, v0, u_prev, t0, vt = map(lambda a: np.asarray(a, float), (p0, v0, u_prev, t0, vt))
        rel = p0 - t0
        n0 = rel / max(np.linalg.norm(rel), 1e-6)
        T = t0 + np.outer(np.arange(N + 1) * dt, vt)
        nr = n0 if n_ref is None else np.asarray(n_ref, float) / max(np.linalg.norm(n_ref), 1e-6)
        R = T + d * nr

        q = self.q0.copy()
        xi = self._xidx[1:]
        q[xi] = -2 * self.q_pos * R[1:, 0]; q[xi + 1] = -2 * self.q_pos * R[1:, 1]
        q[xi + 2] = -2 * self.q_vel * vt[0]; q[xi + 3] = -2 * self.q_vel * vt[1]
        iu0 = self._iu(0); q[iu0:iu0 + 2] = -2 * self.r_du * u_prev

        lo, hi = self.lo0.copy(), self.hi0.copy()
        x0 = np.r_[p0, v0]; lo[:4] = x0; hi[:4] = x0
        lo[self.row_dist] = d_min + T[1:] @ n0

        Av = self.Av.copy()
        Av[self.n_dist_idx[:, 0]] = n0[0]; Av[self.n_dist_idx[:, 1]] = n0[1]

        self.m.update(q=q, l=lo, u=hi, Ax=Av[self.perm])
        res = self.m.solve()
        z = res.x
        if z is None or res.info.status_val not in (1, 2):
            return np.clip(u_prev, -self.vmax, self.vmax), None, T
        u0 = z[iu0:iu0 + 2].copy()
        Xp = np.c_[z[self._xidx], z[self._xidx + 1]]
        return u0, Xp, T
