"""Simulation-only source layouts. Never imported by the inspection controller."""
import numpy as np
from volume_flow import fixture


def parse(spec):
    """Parse EDGE:RATIO pairs; an empty string is the no-source control."""
    result = []
    for item in spec.split(',') if spec else []:
        edge, sep, ratio = item.strip().rpartition(':')
        if not sep or not edge:
            raise ValueError('source must be EDGE:RATIO')
        value = float(ratio)
        if not 0. <= value <= 1.:
            raise ValueError('source ratio outside riser')
        result.append((edge, value))
    return result


def build(folder, spec, wind):
    """Superpose linear tracer responses; sources are audit-only metadata."""
    parts = parse(spec)
    if not parts:
        grid = fixture(folder, wind=wind)
        grid['c'] = np.zeros_like(grid['c'])
        grid['sources'] = np.empty((0, 3))
        return grid
    grids = [fixture(folder, edge, ratio, wind) for edge, ratio in parts]
    grid = grids[0]
    grid['c'] = sum((item['c'] for item in grids[1:]), grid['c'].copy())
    grid['sources'] = np.vstack([item['source'] for item in grids])
    grid['mass_error'] = max(item['mass_error'] for item in grids)
    return grid
