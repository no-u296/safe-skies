"""Offline 2D map previews; reference lines are not optimized flight paths."""

import os
from pathlib import Path

import plotly.graph_objects as go
from shapely.geometry import shape


def save_preview(path, title, buildings, points=()):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure = go.Figure()
    outlines_x, outlines_y = [], []
    for feature in buildings["features"]:
        geometry = shape(feature["geometry"])
        polygons = [geometry] if geometry.geom_type == "Polygon" else geometry.geoms
        for polygon in polygons:
            for ring in [polygon.exterior, *polygon.interiors]:
                x, y = ring.xy
                outlines_x.extend([*x, None])
                outlines_y.extend([*y, None])
    figure.add_trace(go.Scatter(x=outlines_x, y=outlines_y, mode="lines",
                               line={"color": "#62788a", "width": 1}, name="Buildings"))
    if points:
        for point in points[1:]:
            figure.add_trace(go.Scatter(
                x=[points[0]["xy_m"][0], point["xy_m"][0]],
                y=[points[0]["xy_m"][1], point["xy_m"][1]],
                mode="lines", line={"dash": "dash", "color": "#cc7a27"},
                name="Reference line (not a flight path)", showlegend=False))
        figure.add_trace(go.Scatter(
            x=[p["xy_m"][0] for p in points], y=[p["xy_m"][1] for p in points],
            mode="markers+text", text=[p["label"] for p in points], textposition="top center",
            marker={"size": 12, "color": ["#d1495b", *["#00798c"]*(len(points)-1)]},
            name="Amazon locations"))
    figure.update_layout(title=title, template="plotly_white", xaxis_title="Local east (m)",
                         yaxis_title="Local north (m)", yaxis={"scaleanchor": "x"},
                         annotations=[{"text": "© OpenStreetMap contributors · Dashed lines are unoptimized references",
                                       "xref": "paper", "yref": "paper", "x": 0, "y": -0.18,
                                       "showarrow": False}], margin={"b": 100})
    figure.write_html(path.with_suffix(".html"), include_plotlyjs=True)

    os.environ.setdefault("MPLCONFIGDIR", str(Path(".venv/matplotlib").resolve()))
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axis = plt.subplots(figsize=(10, 8))
    for feature in buildings["features"]:
        geometry = shape(feature["geometry"])
        polygons = [geometry] if geometry.geom_type == "Polygon" else geometry.geoms
        for polygon in polygons:
            for ring in [polygon.exterior, *polygon.interiors]:
                axis.plot(*ring.xy, color="#62788a", linewidth=0.5)
    for index, point in enumerate(points):
        x, y = point["xy_m"]
        axis.scatter(x, y, color="#d1495b" if index == 0 else "#00798c", zorder=3)
        axis.annotate(point["label"], (x, y), xytext=(6, 6), textcoords="offset points")
        if index:
            axis.plot([0, x], [0, y], "--", color="#cc7a27", linewidth=1)
    axis.set(title=title, xlabel="Local east (m)", ylabel="Local north (m)")
    axis.set_aspect("equal")
    if points:
        axis.margins(0.15)
    axis.grid(alpha=0.2)
    fig.text(0.1, 0.015, "© OpenStreetMap contributors · Dashed lines are unoptimized references", fontsize=8)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(path.with_suffix(".png"), dpi=160)
    plt.close(fig)
