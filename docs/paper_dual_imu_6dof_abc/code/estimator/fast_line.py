"""Scalar 6PUS axis fit with the existing two Huber reweightings."""
import numpy as np

from estimation import CausalLine


class FastCausalLine(CausalLine):
    def at(self, t):
        fit = self._fit(t)
        self.slope_variance = None if fit is None else float(fit[2][1, 1] * fit[3])
        return fit

    def _fit(self, t):
        if len(self.samples) < 3 or t < self.samples[-1][0]-1e-12 or t-self.samples[-1][0] > .15:
            return None
        times, values = zip(*self.samples)
        times = np.asarray(times)
        if np.any(np.diff(times) > .15):
            return None
        y = np.asarray(values)
        if y.ndim != 1:
            return super().at(t)
        dt = times-t
        w = np.ones(len(dt))
        for iteration in range(3):
            total = w.sum()
            dt_mean = w @ dt / total
            y_mean = w @ y / total
            centered = dt-dt_mean
            spread = w @ (centered*centered)
            # The frozen implementation uses a 1e-15 relative pinv cutoff
            # for X'WX. Use it for the same rank-deficient cases.
            if spread <= 1e-15*total*(1+dt_mean**2)**2:
                return super().at(t)
            slope = (w*centered) @ (y-y_mean) / spread
            intercept = y_mean - slope*dt_mean
            residual = y-intercept-slope*dt
            if iteration < 2:
                scale = max(np.median(np.abs(residual))*1.4826,self.floor)
                w = np.minimum(1.,2.5/np.maximum(np.abs(residual)/scale,1e-12))
        inv = np.array([[1/total+dt_mean**2/spread,-dt_mean/spread],[-dt_mean/spread,1/spread]])
        variance = max(np.mean(residual**2),25e-6**2/12)
        return intercept,slope,inv,variance,float(times[-1]),float(times[-1]-times[0])
