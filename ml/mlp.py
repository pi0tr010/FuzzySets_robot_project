"""Multilayer perceptron used as the neural-network baseline for ANFIS.

One hidden layer with tanh, linear output, trained with Adam (scikit-learn
MLPRegressor, one partial_fit call per epoch so learning curves and early
stopping on the validation set work the same way as for ANFIS).
"""
import copy
import time
import warnings

import numpy as np
from sklearn.exceptions import ConvergenceWarning
from sklearn.neural_network import MLPRegressor


class MLP:
    def __init__(self, hidden, epochs=500, lr=1e-3, batch_size=64, alpha=1e-5, seed=0):
        self.hidden = hidden
        self.epochs = epochs
        self.lr = lr
        self.batch_size = batch_size
        self.alpha = alpha
        self.seed = seed
        self.history = {"train_rmse": [], "val_rmse": []}

    @property
    def n_params(self):
        return sum(w.size for w in self.net.coefs_) + sum(b.size for b in self.net.intercepts_)

    def _std(self, x, y=None):
        xs = (x - self.x_mean) / self.x_std
        if y is None:
            return xs
        return xs, (y - self.y_mean) / self.y_std

    def _predict_std(self, xs):
        return self.net.predict(xs).reshape(len(xs), -1)

    def fit(self, x, y, x_val=None, y_val=None, verbose=False):
        y = y.reshape(len(y), -1)
        self.n_out = y.shape[1]
        self.x_mean, self.x_std = x.mean(0), x.std(0) + 1e-9
        self.y_mean, self.y_std = y.mean(0), y.std(0) + 1e-9
        xs, ys = self._std(x, y)
        has_val = x_val is not None
        if has_val:
            xv, yv = self._std(x_val, y_val.reshape(len(y_val), -1))
        target = ys if self.n_out > 1 else ys.ravel()

        self.net = MLPRegressor(hidden_layer_sizes=(self.hidden,), activation="tanh",
                                solver="adam", learning_rate_init=self.lr,
                                batch_size=min(self.batch_size, len(xs)), alpha=self.alpha,
                                shuffle=True, random_state=self.seed)
        best = (np.inf, None)
        t0 = time.perf_counter()
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", ConvergenceWarning)
            for epoch in range(1, self.epochs + 1):
                self.net.partial_fit(xs, target)
                train_rmse = float(np.sqrt(np.mean(((self._predict_std(xs) - ys) * self.y_std) ** 2)))
                self.history["train_rmse"].append(train_rmse)
                score = train_rmse
                if has_val:
                    score = float(np.sqrt(np.mean(((self._predict_std(xv) - yv) * self.y_std) ** 2)))
                    self.history["val_rmse"].append(score)
                if score < best[0]:
                    best = (score, (copy.deepcopy(self.net.coefs_), copy.deepcopy(self.net.intercepts_)))
                if verbose and (epoch % 100 == 0 or epoch == 1):
                    extra = f"  val {self.history['val_rmse'][-1]:.5f}" if has_val else ""
                    print(f"    MLP   epoch {epoch:4d}  train {train_rmse:.5f}{extra}", flush=True)

        self.net.coefs_, self.net.intercepts_ = best[1]
        self.best_epoch = int(np.argmin(self.history["val_rmse" if has_val else "train_rmse"])) + 1
        self.train_time_s = time.perf_counter() - t0
        return self

    def predict(self, x):
        return self._predict_std(self._std(x)) * self.y_std + self.y_mean
