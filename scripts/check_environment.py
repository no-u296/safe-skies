"""Check imports and both solver backends without downloading project data."""

from importlib.metadata import version

import cvxpy as cp
import matplotlib
import numpy as np
import plotly.graph_objects as go
import pyproj
import streamlit
from shapely.geometry import Polygon


def main():
    for package in (
        "safe-skies", "numpy", "scipy", "cvxpy", "shapely", "pyproj", "plotly",
        "streamlit", "matplotlib",
    ):
        print(f"{package}: {version(package)}")

    matplotlib.use("Agg")
    assert streamlit.__version__
    assert Polygon([(0, 0), (1, 0), (0, 1)]).area == 0.5
    transformer = pyproj.Transformer.from_crs("EPSG:4326", "EPSG:32611", always_xy=True)
    assert np.all(np.isfinite(transformer.transform(-118.25, 34.05)))
    figure = go.Figure(go.Scatter3d(x=[0, 1], y=[0, 1], z=[0, 1]))
    assert "scatter3d" in figure.to_html(include_plotlyjs=True, full_html=True)
    print("Geometry, coordinate transform, and standalone 3D HTML: OK")

    # A known optimum checks that each backend actually executes.
    for solver in ("OSQP", "CLARABEL"):
        x = cp.Variable(2)
        problem = cp.Problem(cp.Minimize(cp.sum_squares(x)), [x >= [1.0, 2.0]])
        problem.solve(solver=solver)
        if problem.status != cp.OPTIMAL or not np.allclose(x.value, [1, 2], atol=1e-4):
            raise RuntimeError(f"{solver} failed the environment check: {problem.status}")
        print(f"{solver}: OK (objective={problem.value:.6f}, expected=5)")


if __name__ == "__main__":
    main()
