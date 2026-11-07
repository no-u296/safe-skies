"""Offline trajectory playback from saved states; no optimization in the viewer."""

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from shapely.geometry import shape


def save_trajectory_preview(path, scenario, buildings, trajectory, report):
    p, v, a = (trajectory[k] for k in ("position_m", "velocity_m_s", "acceleration_m_s2"))
    time, dt = trajectory["time_s"], scenario["dt_s"]
    fig = make_subplots(rows=1, cols=2, specs=[[{"type": "scene"}, {"type": "xy"}]],
                        subplot_titles=("3D overhead flight", "Top view (m)"))
    for feature in buildings["features"]:
        props = feature["properties"]
        geometry = shape(feature["geometry"])
        for polygon in getattr(geometry, "geoms", [geometry]):
            color = "#d99840" if props["height_assumed"] else "#788da3"
            x, y = polygon.exterior.xy
            height = props["modeled_height_m"]
            xs, ys, zs = list(x)+[None]+list(x), list(y)+[None]+list(y), [0]*len(x)+[None]+[height]*len(x)
            for px, py in zip(x, y, strict=True):
                xs += [None, px, px]
                ys += [None, py, py]
                zs += [None, 0, height]
            fig.add_trace(go.Scatter3d(x=xs, y=ys, z=zs, mode="lines",
                                      line={"color": color, "width": 2}, showlegend=False,
                                      name=f"{props['osm_id']} · {height:g} m · "
                                           + ("assumed" if props["height_assumed"] else "OSM")), 1, 1)
            fig.add_trace(go.Scatter(x=list(x), y=list(y), mode="lines", fill="toself",
                                    line={"color": color, "width": 1}, opacity=0.4,
                                    showlegend=False, hoverinfo="skip"), 1, 2)
    colors = ["#2066df", "#df3257", "#26a269", "#9141ac", "#e5a50a"]
    for i, positions in enumerate(p):
        color = colors[i % len(colors)]
        fig.add_trace(go.Scatter3d(x=positions[:, 0], y=positions[:, 1], z=positions[:, 2],
                                  mode="lines", line={"color": color, "width": 5},
                                  name=f"Drone {i+1}"), 1, 1)
        fig.add_trace(go.Scatter(x=positions[:, 0], y=positions[:, 1], mode="lines",
                                line={"color": color}, showlegend=False), 1, 2)
    marker_indices = [len(fig.data), len(fig.data)+1]
    fig.add_trace(go.Scatter3d(x=p[:, 0, 0], y=p[:, 0, 1], z=p[:, 0, 2], mode="markers",
                              marker={"size": 6, "color": colors[:len(p)]},
                              name="Current positions", showlegend=False), 1, 1)
    fig.add_trace(go.Scatter(x=p[:, 0, 0], y=p[:, 0, 1], mode="markers",
                            marker={"size": 10, "color": colors[:len(p)]}, showlegend=False), 1, 2)
    # Playback uses exact constant-acceleration interpolation, including fractional steps.
    frames = []
    for t in np.linspace(0, time[-1], 121):
        k = min(int(t/dt), len(time)-2)
        tau = t-time[k]
        current = p[:, k]+tau*v[:, k]+0.5*tau*tau*a[:, k]
        frames.append(go.Frame(name=f"{t:.1f}", traces=marker_indices, data=[
            go.Scatter3d(x=current[:, 0], y=current[:, 1], z=current[:, 2]),
            go.Scatter(x=current[:, 0], y=current[:, 1])]))
    fig.frames = frames
    independent = "PASS" if report["independent_feasible"] else "FAIL"
    joint = "PASS" if report["joint_feasible"] else "FAIL"
    fig.update_layout(
        title=f"Independent QP · individual checks {independent} · joint checks {joint}",
        scene={"aspectmode": "data", "xaxis_title": "East (m)", "yaxis_title": "North (m)",
               "zaxis_title": "Altitude (m)", "zaxis": {"range": [0, scenario['config']['altitude_ceiling_m']]}},
        xaxis_title="East (m)", yaxis_title="North (m)", yaxis={"scaleanchor": "x"},
        height=760, margin={"b": 150},
        updatemenus=[{"type": "buttons", "y": -0.08, "buttons": [
            {"label": "Play", "method": "animate", "args": [None, {
                "frame": {"duration": 50, "redraw": True}, "fromcurrent": True,
                "transition": {"duration": 0}}]},
            {"label": "Pause", "method": "animate", "args": [[None], {
                "mode": "immediate", "frame": {"duration": 0, "redraw": False}}]}]}],
        sliders=[{"y": -0.18, "currentvalue": {"prefix": "Time (s): "}, "steps": [
            {"label": frame.name, "method": "animate", "args": [[frame.name], {
                "mode": "immediate", "frame": {"duration": 0, "redraw": True},
                "transition": {"duration": 0}}]} for frame in frames]}])
    fig.add_annotation(x=0, y=-0.3, xref="paper", yref="paper", showarrow=False,
                       text="© OpenStreetMap contributors · orange: assumed heights · inflated footprints"
                            "<br>Hover-to-hover only; flat terrain. Height assumptions are not observed bounds.")
    fig.write_html(path, include_plotlyjs=True, auto_play=False)


def save_diagnostics(path, scenario, trajectory, report):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    time = trajectory["time_s"]
    fig, grid = plt.subplots(2, 2, figsize=(11, 8))
    axes = grid.ravel()
    for i in range(len(trajectory["position_m"])):
        axes[0].plot(time, trajectory["position_m"][i, :, 2], label=f"Drone {i+1}")
        axes[1].plot(time, np.max(np.abs(trajectory["velocity_m_s"][i]), axis=1))
        axes[2].step(time[:-1], np.max(np.abs(trajectory["acceleration_m_s2"][i]), axis=1),
                     where="post")
    for ax, label in zip(axes[:3], ["Altitude (m)", "Max |velocity component| (m/s)",
                               "Max |acceleration component| (m/s²)"], strict=True):
        ax.set(xlabel="Time (s)", ylabel=label)
        ax.grid(alpha=0.25)
    axes[0].legend()
    cfg = scenario["config"]
    axes[0].set_ylim(0, cfg["altitude_ceiling_m"])
    axes[1].axhline(cfg["velocity_component_limit_m_s"], color="grey", linestyle="--")
    axes[2].axhline(cfg["acceleration_component_limit_m_s2"], color="grey", linestyle="--")
    fine_time = np.linspace(0, time[-1], 601)
    dt = scenario["dt_s"]
    indices = np.minimum((fine_time/dt).astype(int), len(time)-2)
    tau = (fine_time-time[indices])[None, :, None]
    p, v, a = (trajectory[k] for k in ("position_m", "velocity_m_s", "acceleration_m_s2"))
    samples = p[:, indices]+tau*v[:, indices]+0.5*tau*tau*a[:, indices]
    for pair in report["pairwise_minima"]:
        i, j = pair["drones"]
        axes[3].plot(fine_time, np.linalg.norm(samples[i]-samples[j], axis=1),
                     label=f"Drones {i+1}–{j+1}")
        axes[3].plot(pair["time_s"], pair["minimum_distance_m"], "rx",
                     label=f"Exact min {pair['minimum_distance_m']:.3f} m")
    axes[3].axhline(cfg["separation_m"], color="red", linestyle="--", label="Requirement")
    axes[3].set(xlabel="Time (s)", ylabel="Pairwise distance (m)")
    axes[3].grid(alpha=0.25)
    axes[3].legend()
    fig.suptitle("Independent QP · component bounds, not Euclidean norm caps")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def save_corridor_overview(path, result):
    """Report figure of actual modeled roofs, surface flights and corridor footprints."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as PolygonPatch
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(15, 8))
    top = fig.add_subplot(121)
    scene = fig.add_subplot(122, projection="3d")
    faces, face_colors = [], []
    for feature in result["buildings"]["features"]:
        props = feature["properties"]
        color = "#ba8e4d" if props["height_assumed"] else "#91a6b5"
        if props["modeled_height_source"] == "manual_override":
            color = "#a477c7"
        geometry = shape(feature["geometry"])
        for polygon in getattr(geometry, "geoms", [geometry]):
            xy = np.array(polygon.exterior.coords)
            top.add_patch(PolygonPatch(xy, facecolor=color, edgecolor="white", linewidth=0.15, alpha=0.6))
            height = props["modeled_height_m"]
            # Polygon tops/side walls, without assuming convex footprint geometry.
            from shapely.ops import triangulate
            for tri in triangulate(polygon):
                if polygon.covers(tri):
                    faces.append([(x, y, height) for x, y in list(tri.exterior.coords)[:3]])
                    face_colors.append(color)
            for a, b in zip(xy[:-1], xy[1:], strict=True):
                faces.append([(*a, 0), (*b, 0), (*b, height), (*a, height)])
                face_colors.append(color)
    scene.add_collection3d(Poly3DCollection(faces, facecolors=face_colors, edgecolors="none", alpha=0.55))
    colors = ["#2166c5", "#d44960", "#14856f"]
    p = np.asarray(result["trajectory"]["position_m"])
    for i, positions in enumerate(p):
        label = f"Drone {i+1} → {result['scenario']['source_instance']['stops'][i]['stop_id']}"
        top.plot(positions[:, 0], positions[:, 1], color=colors[i], linewidth=1.8, label=label)
        scene.plot(*positions.T, color=colors[i], linewidth=2)
        top.scatter(positions[[0, -1], 0], positions[[0, -1], 1], color=colors[i], s=25, marker="s")
        scene.scatter(*positions[[0, -1]].T, color=colors[i], s=20, marker="s")
        for cell in result["corridors"]["drone_cells"][i]:
            polygon = np.array(cell["footprint"]["coordinates"][0])
            top.plot(polygon[:, 0], polygon[:, 1], color=colors[i], linewidth=0.6, alpha=0.5)
    domain = shape(result["corridors"]["map_domain"])
    x0, y0, x1, y1 = domain.bounds
    top.set(xlim=(x0, x1), ylim=(y0, y1), xlabel="East (m)", ylabel="North (m)",
            title="Top view · fixed convex corridor boundaries")
    top.set_aspect("equal")
    top.legend(fontsize=8, loc="lower right")
    scene.set(xlim=(x0, x1), ylim=(y0, y1), zlim=(0, 60),
              xlabel="East (m)", ylabel="North (m)", zlabel="Altitude (m)",
              title="Surface-to-surface flight · vertical display ×6")
    scene.set_box_aspect((x1-x0, y1-y0, 60*6))
    scene.view_init(elev=35, azim=-65)
    fig.suptitle("Safe Skies · real DLA5 buildings and three independent optimized flights")
    fig.text(0.5, 0.02, "© OpenStreetMap contributors · orange roofs: assumed heights · "
             "free-ground pads are accessibility proxies · pairwise conflicts remain in this baseline",
             ha="center", fontsize=9)
    fig.tight_layout(rect=(0, 0.09, 1, 0.95))
    fig.savefig(path, dpi=160)
    plt.close(fig)


def continuous_positions(trajectory, dt, fine_time):
    """Exact constant-acceleration positions at arbitrary times (N, len(fine_time), 3)."""
    time = trajectory["time_s"]
    indices = np.minimum((fine_time/dt).astype(int), len(time)-2)
    tau = (fine_time-time[indices])[None, :, None]
    p, v, a = (trajectory[k] for k in ("position_m", "velocity_m_s", "acceleration_m_s2"))
    return p[:, indices]+tau*v[:, indices]+0.5*tau*tau*a[:, indices]


def save_separation_comparison(path, scenario, independent, coordinated, window_s=None):
    """Pairwise distance over time: independent (dashed grey) vs coordinated, per pair."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cfg, dt = scenario["config"], scenario["dt_s"]
    end = independent["time_s"][-1] if window_s is None else min(window_s, independent["time_s"][-1])
    fine = np.linspace(0, end, 1201)
    base = continuous_positions(independent, dt, fine)
    coord = continuous_positions(coordinated, dt, fine)
    pairs = [(i, j) for i in range(len(base)) for j in range(i+1, len(base))]
    fig, axes = plt.subplots(1, len(pairs), figsize=(4.2*len(pairs), 3.6), sharey=True,
                             squeeze=False)
    for ax, (i, j) in zip(axes[0], pairs, strict=True):
        ax.plot(fine, np.linalg.norm(base[i]-base[j], axis=1), color="#8a8f98",
                linestyle="--", linewidth=1.6, label="Independent")
        ax.plot(fine, np.linalg.norm(coord[i]-coord[j], axis=1), color="#2a6fdb",
                linewidth=2, label="Coordinated (SCP)")
        ax.axhline(cfg["separation_m"], color="#c0392b", linewidth=1.2, label="D_safe")
        ax.set(title=f"Drones {i+1}–{j+1}", xlabel="Time (s)")
        ax.grid(alpha=0.25)
    axes[0][0].set_ylabel("Distance (m)")
    axes[0][0].set_ylim(0, 4*cfg["separation_m"])
    axes[0][-1].legend(loc="upper left", frameon=False)
    fig.suptitle(f"Pairwise separation, first {end:g} s (exact continuous motion)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def save_scp_convergence(path, history, separation):
    """SCP iterations as small multiples: effort, worst sampled violation, min separation."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = [h for h in history if "effort" in h]
    it = [h["iteration"] for h in rows]
    accepted = np.array([h["accepted"] for h in rows], dtype=bool)
    series = [("Control effort J (m²/s³)", [h["effort"] for h in rows]),
              ("Worst sampled violation (m)", [h["max_sample_violation_m"] for h in rows]),
              ("Min continuous separation (m)", [h["min_continuous_separation_m"] for h in rows])]
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.6))
    for ax, (label, values) in zip(axes, series, strict=True):
        values = np.asarray(values, float)
        ax.plot(it, values, color="#2a6fdb", linewidth=2)
        ax.plot(np.asarray(it)[accepted], values[accepted], "o", color="#2a6fdb",
                markersize=6, label="accepted")
        ax.plot(np.asarray(it)[~accepted], values[~accepted], "x", color="#8a8f98",
                markersize=7, label="rejected")
        ax.set(title=label, xlabel="SCP iteration")
        ax.ticklabel_format(axis="y", useOffset=False)
        ax.grid(alpha=0.25)
    axes[2].axhline(separation, color="#c0392b", linewidth=1.2, label="D_safe")
    axes[2].legend(frameon=False)
    fig.suptitle("SCP convergence (selected timing)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
