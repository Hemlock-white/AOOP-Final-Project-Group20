"""Gait styles as a Strategy, and the style speed table they are read from.

A `GaitStyle` answers "how long does a stretch of terrain take in this style, and how
risky is it?" The environment, the expert and the baselines only ask styles these
questions; none of them looks at a style's name.

The table format is the shared one of session_briefs/00_common.md (YAML with
cell_size, styles, terrains, switch_time, speed, fail_rate, source).
"""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

DEFAULT_TABLE = Path(__file__).with_name("speed_table.yaml")
TERRAIN_NAMES = ("smooth", "bumpy", "rough", "slippery", "soft", "slope")


@dataclass(frozen=True)
class GaitStyle:
    """One gait style. speed and fail_rate are tuples indexed by terrain id (0..5)."""

    index: int
    name: str
    speed: tuple            # m/s per terrain, 0.0 = cannot traverse
    fail_rate: tuple        # probability of a fall / stuck per 1 m
    source: tuple = ()      # "measured" | "assumed" per terrain

    def traversable(self, terrain):
        return terrain < len(self.speed) and self.speed[terrain] > 0.0

    def hazard_per_m(self, terrain):
        """Constant hazard rate lambda with P(no fail over 1 m) = 1 - fail_rate."""
        f = min(self.fail_rate[terrain], 0.999999)
        return -np.log1p(-f)

    def time(self, terrain, length):
        """Seconds to cross `length` metres of `terrain` (inf if not traversable)."""
        if not self.traversable(terrain):
            return np.inf
        return length / self.speed[terrain]

    def hazard(self, terrain, length):
        """Integrated hazard over `length` metres; P(fail) = 1 - exp(-hazard)."""
        if not self.traversable(terrain):
            return np.inf
        return self.hazard_per_m(terrain) * length


@dataclass
class SpeedTable:
    cell_size: float
    switch_time: float
    styles: list                     # list[GaitStyle], index = style id
    terrains: tuple = TERRAIN_NAMES
    meta: dict = field(default_factory=dict)

    @property
    def n_styles(self):
        return len(self.styles)

    @classmethod
    def from_dict(cls, d):
        terrains = tuple(d.get("terrains", TERRAIN_NAMES))
        if terrains != TERRAIN_NAMES:
            raise ValueError(f"terrain order must be {TERRAIN_NAMES}, got {terrains}")
        styles = []
        for i, name in enumerate(d["styles"]):
            sp = d["speed"][name]
            fr = d.get("fail_rate", {}).get(name, {})
            src = d.get("source", {}).get(name, {})
            styles.append(GaitStyle(
                index=i, name=name,
                speed=tuple(float(sp.get(t, 0.0)) for t in terrains),
                fail_rate=tuple(float(fr.get(t, 0.0)) for t in terrains),
                source=tuple(str(src.get(t, "assumed")) for t in terrains)))
        return cls(cell_size=float(d["cell_size"]), switch_time=float(d.get("switch_time", 0.0)),
                   styles=styles, terrains=terrains, meta=dict(d))

    @classmethod
    def load(cls, path=DEFAULT_TABLE):
        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f))

    def style(self, name_or_index):
        if isinstance(name_or_index, str):
            return next(s for s in self.styles if s.name == name_or_index)
        return self.styles[int(name_or_index)]

    def half_cell_arrays(self, n_codes):
        """(time, hazard) per (style, code) for HALF a straight cell; inf for codes that
        are not a traversable terrain (obstacle, unknown codes)."""
        half = 0.5 * self.cell_size
        tt = np.full((self.n_styles, n_codes), np.inf)
        hh = np.full((self.n_styles, n_codes), np.inf)
        for s in self.styles:
            for t in range(len(self.terrains)):
                tt[s.index, t] = s.time(t, half)
                hh[s.index, t] = s.hazard(t, half)
        return tt, hh

    def best_style_per_terrain(self, fail_penalty):
        """Cheapest style per terrain on long stretches (cost/m = 1/v + K*lambda)."""
        out = {}
        for t, tn in enumerate(self.terrains):
            costs = [s.time(t, 1.0) + fail_penalty * s.hazard(t, 1.0) for s in self.styles]
            out[tn] = self.styles[int(np.argmin(costs))].name
        return out

    def status(self):
        """'measured', 'assumed' or 'mixed' over all entries."""
        srcs = {x for s in self.styles for x in s.source}
        return srcs.pop() if len(srcs) == 1 else "mixed"
