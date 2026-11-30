"""ANFIS - Adaptive Neuro-Fuzzy Inference System (Jang, 1993).

First-order Takagi-Sugeno-Kang model with Gaussian membership functions and
grid partition of the input space (every combination of input MFs is a rule).

    layer 1  mu_ij(x_i) = exp(-(x_i - c_ij)^2 / (2 s_ij^2))      fuzzification
    layer 2  w_r = prod_i mu_i,k(r,i)(x_i)                        rule firing (product T-norm)
    layer 3  wn_r = w_r / sum_q w_q                               normalisation
    layer 4  f_r = p_r . x + q_r                                  first-order consequent
    layer 5  y = sum_r wn_r f_r                                   output (weighted average)

Hybrid learning, one epoch:
    forward pass  - premise (c, s) fixed, y is linear in the consequents, so they
                    are solved exactly by (ridge) least squares;
    backward pass - consequents fixed, gradient of the MSE w.r.t. c and s is
                    back-propagated through layers 5..1 and applied with Adam.

Several outputs share the premise part (same rules), each has own consequents.
"""
import itertools
import time

import numpy as np


class ANFIS:
    def __init__(self, n_mfs, epochs=200, lr=0.02, ridge=1e-6, min_sigma=0.05, seed=0):
        self.n_mfs = list(n_mfs)
        self.epochs = epochs
        self.lr = lr
        self.ridge = ridge
        self.min_sigma = min_sigma
        self.rng = np.random.default_rng(seed)
        self.history = {"train_rmse": [], "val_rmse": []}

    # ------------------------------------------------------------ structure

    @property
    def n_in(self):
        return len(self.n_mfs)

    @property
    def n_rules(self):
        return int(np.prod(self.n_mfs))

    @property
    def n_params(self):
        premise = 2 * len(self.c)
        consequent = self.n_rules * (self.n_in + 1) * self.n_out
        return premise + consequent

    def _init_structure(self, xs):
        centers, sigmas, mf_input, groups = [], [], [], []
        for i, k in enumerate(self.n_mfs):
            lo, hi = np.percentile(xs[:, i], [1, 99])
            if hi - lo < 1e-6:
                lo, hi = lo - 1.0, hi + 1.0
            if k == 1:
                cs = np.array([(lo + hi) / 2])
                ss = np.array([(hi - lo) / 2])
            else:
                cs = np.linspace(lo, hi, k)
                ss = np.full(k, (hi - lo) / (k - 1) / 2)  # neighbours cross at mu = 0.61
            groups.append(range(len(centers), len(centers) + k))
            centers.extend(cs)
            sigmas.extend(ss)
            mf_input.extend([i] * k)
        self.c = np.array(centers, dtype=float)
        self.s = np.array(sigmas, dtype=float)
        self.mf_input = np.array(mf_input)
        self.rule_mf = np.array(list(itertools.product(*groups)))       # (R, n_in) global MF index
        self.U = np.zeros((self.n_rules, len(self.c)))                   # rule-uses-MF incidence
        for r, mfs in enumerate(self.rule_mf):
            self.U[r, mfs] = 1.0
        self.c_init, self.s_init = self.c.copy(), self.s.copy()

    # --------------------------------------------------------------- layers

    def _firing(self, xs):
        """Layers 1-3. Returns (x - c) per MF and the normalised firing strengths."""
        d = xs[:, self.mf_input] - self.c                                 # (N, M)
        log_mu = -d ** 2 / (2 * self.s ** 2)                              # layer 1 (log)
        log_w = log_mu @ self.U.T                                         # layer 2 (log of product)
        log_w -= log_w.max(axis=1, keepdims=True)                         # numerically safe
        w = np.exp(log_w)
        wn = w / w.sum(axis=1, keepdims=True)                             # layer 3
        return d, wn

    def _design(self, xs, wn):
        """Layer 4 regressors: y = A @ P with P stacking all consequent params."""
        xa = np.hstack([xs, np.ones((len(xs), 1))])                       # (N, n+1)
        a = (wn[:, :, None] * xa[:, None, :]).reshape(len(xs), -1)        # (N, R*(n+1))
        return a, xa

    def _lse(self, a, ys):
        ata = a.T @ a
        ata[np.diag_indices_from(ata)] += self.ridge * len(a)
        return np.linalg.solve(ata, a.T @ ys)                             # (R*(n+1), O)

    # ---------------------------------------------------------------- train

    def _std(self, x, y=None):
        xs = (x - self.x_mean) / self.x_std
        if y is None:
            return xs
        return xs, (y - self.y_mean) / self.y_std

    def _rmse(self, xs, ys, p):
        _, wn = self._firing(xs)
        a, _ = self._design(xs, wn)
        err = (a @ p - ys) * self.y_std
        return float(np.sqrt(np.mean(err ** 2)))

    def fit(self, x, y, x_val=None, y_val=None, verbose=False):
        y = y.reshape(len(y), -1)
        self.n_out = y.shape[1]
        self.x_mean, self.x_std = x.mean(0), x.std(0) + 1e-9
        self.y_mean, self.y_std = y.mean(0), y.std(0) + 1e-9
        xs, ys = self._std(x, y)
        has_val = x_val is not None
        if has_val:
            xv, yv = self._std(x_val, y_val.reshape(len(y_val), -1))
        self._init_structure(xs)

        n, o = len(xs), self.n_out
        n_in1 = self.n_in + 1
        m_c = np.zeros_like(self.c); v_c = np.zeros_like(self.c)
        m_s = np.zeros_like(self.s); v_s = np.zeros_like(self.s)
        b1, b2, eps = 0.9, 0.999, 1e-8
        best = (np.inf, None)
        t0 = time.perf_counter()

        for epoch in range(1, self.epochs + 1):
            # forward pass: consequents by least squares
            d, wn = self._firing(xs)
            a, xa = self._design(xs, wn)
            p = self._lse(a, ys)
            y_hat = a @ p
            err = y_hat - ys                                              # (N, O)

            train_rmse = float(np.sqrt(np.mean((err * self.y_std) ** 2)))
            self.history["train_rmse"].append(train_rmse)
            if has_val:
                val_rmse = self._rmse(xv, yv, p)
                self.history["val_rmse"].append(val_rmse)
                score = val_rmse
            else:
                score = train_rmse
            if score < best[0]:
                best = (score, (self.c.copy(), self.s.copy(), p.copy()))

            # backward pass: premise by gradient descent (Adam)
            f = np.einsum("ni,rio->nro", xa, p.reshape(self.n_rules, n_in1, o))
            g = (2.0 / (n * o)) * np.einsum("no,nro->nr", err, f - y_hat[:, None, :]) * wn
            s_mf = g @ self.U                                             # dL/dlog_mu per MF
            grad_c = (s_mf * d / self.s ** 2).sum(0)
            grad_s = (s_mf * d ** 2 / self.s ** 3).sum(0)
            m_c = b1 * m_c + (1 - b1) * grad_c; v_c = b2 * v_c + (1 - b2) * grad_c ** 2
            m_s = b1 * m_s + (1 - b1) * grad_s; v_s = b2 * v_s + (1 - b2) * grad_s ** 2
            bc1, bc2 = 1 - b1 ** epoch, 1 - b2 ** epoch
            self.c -= self.lr * (m_c / bc1) / (np.sqrt(v_c / bc2) + eps)
            self.s -= self.lr * (m_s / bc1) / (np.sqrt(v_s / bc2) + eps)
            self.s = np.maximum(self.s, self.min_sigma)

            if verbose and (epoch % 25 == 0 or epoch == 1):
                extra = f"  val {self.history['val_rmse'][-1]:.5f}" if has_val else ""
                print(f"    ANFIS epoch {epoch:4d}  train {train_rmse:.5f}{extra}", flush=True)

        self.c, self.s, self.p = best[1]
        self.best_epoch = int(np.argmin(self.history["val_rmse" if has_val else "train_rmse"])) + 1
        self.train_time_s = time.perf_counter() - t0
        return self

    # -------------------------------------------------------------- predict

    def predict(self, x):
        xs = self._std(x)
        _, wn = self._firing(xs)
        a, _ = self._design(xs, wn)
        return a @ self.p * self.y_std + self.y_mean

    def membership(self, i, grid):
        """MF curves of input i (original units) for plotting: (k, len(grid)), init and trained."""
        idx = np.where(self.mf_input == i)[0]
        gs = (grid - self.x_mean[i]) / self.x_std[i]
        cur = np.exp(-(gs[None, :] - self.c[idx, None]) ** 2 / (2 * self.s[idx, None] ** 2))
        ini = np.exp(-(gs[None, :] - self.c_init[idx, None]) ** 2 / (2 * self.s_init[idx, None] ** 2))
        return ini, cur

    def consequents(self):
        """(O, R, n_in+1) consequent parameters in standardised units."""
        return self.p.reshape(self.n_rules, self.n_in + 1, self.n_out).transpose(2, 0, 1)
