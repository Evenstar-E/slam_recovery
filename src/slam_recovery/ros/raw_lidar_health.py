"""The frozen beam and azimuth observations, independent of estimator state."""

from collections import Counter

import numpy as np

from .cloud_repair import shift_z_cloud


NS = 1_000_000_000
ATTEMPT_NS = 4 * NS
MAX_ATTEMPTS = 3
RAY_SLACK_M = 1e-5


def _columns(message):
    fields = {field.name: field for field in message.fields}
    order = ">" if message.is_bigendian else "<"

    def column(name, datatype, dtype):
        field = fields[name]
        if field.datatype != datatype or field.count != 1:
            raise ValueError(f"Unexpected PointCloud2 field {name}")
        return np.ndarray(
            (message.height, message.width), dtype=order + dtype, buffer=message.data,
            offset=field.offset, strides=(message.row_step, message.point_step),
        ).ravel()

    x, y, z = (column(axis, 7, "f4") for axis in "xyz")
    ring = column("ring", 2, "u1") if fields["ring"].datatype == 2 else column("ring", 4, "u2")
    distance = column("range", 6, "u4") if "range" in fields else None
    return x, y, z, ring, distance


def _rays(x, y, z, ring):
    radial = np.hypot(x.astype(np.float64), y.astype(np.float64))
    z = z.astype(np.float64)
    mask = np.isfinite(radial) & np.isfinite(z) & (np.hypot(radial, z) >= 4)
    return radial[mask], z[mask], ring[mask]


def _residuals(rays, model):
    radial, z, rings = rays
    for ring, (slope, intercept) in model.items():
        match = rings == ring
        if np.any(match):
            yield ring, z[match] - (slope * radial[match] + intercept)


def _holdout(rays, model):
    odd = [np.abs(values) for ring, values in _residuals(rays, model) if ring % 2]
    return float(np.median(np.concatenate(odd))) if odd else None


def _beam_readings(rays, model):
    even = [np.median(values) for ring, values in _residuals(rays, model) if not ring % 2]
    if not even:
        return None, None
    return float(np.median(even)), _holdout(rays, model)


def _coverage(x, y, z, sensor_range):
    good = np.isfinite(x) & np.isfinite(y) & (np.hypot(x, y) > 1.0)
    azimuth = np.floor((np.arctan2(y[good], x[good]) + np.pi) * 36 / (2 * np.pi))
    bins = len(np.unique(azimuth.astype(int).clip(0, 35)))
    valid_returns = np.isfinite(z) if sensor_range is None else sensor_range > 0
    return bins, int(np.count_nonzero(good & valid_returns))


class RawLidarHealth:
    """Classify raw geometry and keep warm-up and ambiguous observations explicit."""

    def __init__(self, *, return_loss=False):
        self.first_stamp = None
        self.return_counts = [] if return_loss else None
        self.return_limit = None
        self.attempt = 0
        self.training = []
        self.validation = []
        self.sectors = []
        self.model = None
        self.limit = None

    def _freeze(self):
        counts = Counter(int(key) for _, _, rings in self.training for key in rings)
        weak = {key: count for key, count in counts.items() if count < 20}
        if not counts or weak:
            return dict(reason="insufficient_training", by_ring=dict(counts), weak=weak)
        if len(self.validation) < 8:
            return dict(reason="insufficient_verification_frames", frames=len(self.validation))
        radial, z, rings = (np.concatenate([row[i] for row in self.training]) for i in range(3))
        model = {}
        for ring in sorted(counts):
            matching = rings == ring
            design = np.column_stack((radial[matching], np.ones(counts[ring])))
            model[ring] = np.linalg.lstsq(design, z[matching], rcond=None)[0]
        probes = []
        for rays in self.validation:
            shift, residual = _beam_readings(rays, model)
            if shift is None:
                return dict(reason="missing_verification_beams")
            if residual is None:
                return dict(reason="nonfinite_original_verification")
            probes.append(max(abs(shift), residual))
        self.model = model
        self.limit = max(probes) + RAY_SLACK_M
        return None

    def observe(self, message):
        stamp = message.header.stamp.to_nsec()
        if self.first_stamp is None:
            self.first_stamp = stamp
        if self.attempt == MAX_ATTEMPTS:
            return dict(stamp=stamp, level="unarmed")
        elapsed = stamp - self.first_stamp - self.attempt * ATTEMPT_NS
        if self.model is None and elapsed >= ATTEMPT_NS:
            failure = self._freeze()
            self.training.clear()
            self.validation.clear()
            if failure is not None:
                self.attempt += 1
                self.sectors.clear()
                if self.return_counts is not None:
                    self.return_counts.clear()
                return dict(stamp=stamp, level="calibration_unqualified",
                            attempt=self.attempt, qualification=failure)
            if self.return_counts is not None:
                # Reuse the frozen sparse-localization rule from the successful prefix.
                self.return_limit = 0.5 * float(np.median(self.return_counts))
                self.return_counts = None

        x, y, z, ring, sensor_range = _columns(message)
        bins, count = _coverage(x, y, z, sensor_range)
        if self.model is None:
            self.sectors.append(bins)
            if self.return_counts is not None:
                self.return_counts.append(count)
            if NS <= elapsed < 2 * NS:
                self.training.append(_rays(x, y, z, ring))
            elif elapsed >= 2 * NS:
                self.validation.append(_rays(x, y, z, ring))
            return dict(stamp=stamp, level="calibrating", azimuth_bins=bins)

        shift, residual = _beam_readings(_rays(x, y, z, ring), self.model)
        corrected = None
        if shift is not None and abs(shift) > self.limit:
            cx, cy, cz, cring, _ = _columns(shift_z_cloud(message, -shift))
            corrected = _holdout(_rays(cx, cy, cz, cring), self.model)
        reasons = ["azimuth_coverage"] if bins < 0.5 * np.median(self.sectors) else []
        if shift is None or residual is None:
            level = "ambiguous"
        elif abs(shift) > self.limit and corrected is not None and corrected <= self.limit:
            level = "confirmed"
        elif reasons or max(abs(shift), residual) > self.limit:
            level = "ambiguous"
        else:
            level = "healthy"
        result = dict(
            stamp=stamp, level=level, azimuth_bins=bins, raw_points=count, shift_m=shift,
            residual_m=residual, corrected_m=corrected, geometry_reasons=reasons, limit_m=self.limit,
        )
        if self.return_limit is not None and self.return_limit > 0:
            result["return_loss"] = dict(limit_points=self.return_limit, below=count < self.return_limit)
        return result
