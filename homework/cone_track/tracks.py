from __future__ import annotations
import json
from dataclasses import dataclass
from pathlib import Path
import numpy as np
DIR = Path(__file__).resolve().parent / 'tracks'
GROUPS: dict[str, tuple[str, ...]] = {'AC': ('A', 'C'), 'BD': ('B', 'D'), 'real': ('real_1121', 'real_1206')}
NAMES: tuple[str, ...] = ('A', 'C', 'B', 'D', 'real_1121', 'real_1206')

def group_of(name: str) -> str:
    for g, items in GROUPS.items():
        if name in items:
            return g
    return 'custom'

@dataclass
class Track:
    name: str
    group: str
    cones: np.ndarray
    cone_radius: float
    cone_probs: np.ndarray
    walls: np.ndarray
    wall_probs: np.ndarray
    hit_cells: np.ndarray
    hit_cell_size: float
    outer: np.ndarray
    inner: np.ndarray
    centerline: np.ndarray
    lap_length: float
    start: tuple
    tape: np.ndarray

def _raw(name: str) -> dict:
    try:
        from homework.cone_track._trackdata import DATA
        return DATA[name]
    except ImportError:
        return json.loads((DIR / f'{name}.json').read_text(encoding='utf-8'))

def load(name: str) -> Track:
    d = _raw(name)
    cones = np.array(d['cones'], float).reshape(-1, 2)
    cone_probs = np.array(d.get('cone_probs', np.full(len(cones), 0.98)), float).reshape(-1)
    walls = np.array(d.get('walls', []), float).reshape(-1, 2, 2)
    wall_probs = np.array(d.get('wall_probs', np.full(len(walls), 0.8)), float).reshape(-1)
    hit_cells = np.array(d.get('hit_cells', []), float).reshape(-1, 3)
    tape = np.array(d.get('tape', []), float).reshape(-1, 2, 2)
    return Track(name=d['name'], group=d.get('group', group_of(d['name'])), cones=cones, cone_radius=float(d['cone_radius_m']), cone_probs=cone_probs, walls=walls, wall_probs=wall_probs, hit_cells=hit_cells, hit_cell_size=float(d.get('hit_cell_size_m', 0.1)), outer=np.array(d['outer'], float).reshape(-1, 2), inner=np.array(d['inner'], float).reshape(-1, 2), centerline=np.array(d['centerline'], float).reshape(-1, 2), lap_length=float(d['lap_length_m']), start=tuple((float(v) for v in d['start'])), tape=tape)

def expand_tracks(spec: list[str] | tuple[str, ...]) -> list[str]:
    out: list[str] = []
    for item in spec:
        if item == 'all':
            items = NAMES
        elif item in GROUPS:
            items = GROUPS[item]
        else:
            items = (item,)
        for name in items:
            if name not in out:
                out.append(name)
    return out

def inside(poly: np.ndarray, p) -> bool:
    x, y = p
    xs, ys = (poly[:, 0], poly[:, 1])
    xn, yn = (np.roll(xs, -1), np.roll(ys, -1))
    hit = ((ys > y) != (yn > y)) & (x < (xn - xs) * (y - ys) / np.where(yn == ys, 1e-12, yn - ys) + xs)
    return bool(np.count_nonzero(hit) % 2)

def inside_many(poly: np.ndarray, pts: np.ndarray) -> np.ndarray:
    pts = np.asarray(pts, float).reshape(-1, 2)
    if not len(pts):
        return np.zeros(0, bool)
    x, y = (pts[:, 0:1], pts[:, 1:2])
    xs, ys = (poly[None, :, 0], poly[None, :, 1])
    xn, yn = (np.roll(xs, -1, axis=1), np.roll(ys, -1, axis=1))
    dy = np.where(yn == ys, 1e-12, yn - ys)
    hit = ((ys > y) != (yn > y)) & (x < (xn - xs) * (y - ys) / dy + xs)
    return (np.count_nonzero(hit, axis=1) % 2).astype(bool)
