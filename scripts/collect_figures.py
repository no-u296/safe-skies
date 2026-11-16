"""Gather the figures used in the presentation and report into outputs/figures/.

Each figure is copied from the run that generated it (nothing is re-plotted), with a
numbered name and an index listing its source, so slides and the report cite one place.
Missing sources are listed rather than silently skipped.
"""

import shutil
from pathlib import Path

FIGURES = [
    ("overview", "outputs/corridors/dla5-urban-n3/overview.png",
     "Real DLA5 buildings, convex corridors and the three independent flights"),
    ("independent-diagnostics", "outputs/corridors/dla5-urban-n3/diagnostics.png",
     "Independent QPs: altitude, speed, acceleration and pairwise distance"),
    ("separation", "outputs/coordinated/dla5-urban-n3/separation.png",
     "Pairwise distance: independent vs coordinated (SCP)"),
    ("scp-convergence", "outputs/coordinated/dla5-urban-n3/scp_convergence.png",
     "SCP iterations on the selected timing"),
    ("coordinated-diagnostics", "outputs/coordinated/dla5-urban-n3/diagnostics.png",
     "Coordinated solution: motion limits and separation"),
    ("experiments", "outputs/experiments/experiments.png",
     "Price of realism vs D_safe, effort vs horizon, price vs fleet size"),
    ("easy-methods", "outputs/methods/dla5-urban-n3/convergence.png",
     "Easy problem: QP vs barrier + Newton vs barrier + gradient descent"),
    ("newton-barrier", "outputs/newton/dla5-urban-n3-drone1/newton_barrier.png",
     "Newton decrement, central path and the barrier parameter (real drone 1)"),
    ("first-order", "outputs/newton/synthetic/first_order.png",
     "Gradient descent (Armijo/Wolfe), coordinate descent vs Newton; Hessian conditioning"),
]


def main():
    target = Path("outputs/figures")
    target.mkdir(parents=True, exist_ok=True)
    lines, missing = ["# Figures", "", "| # | File | Shows | Source |", "| --- | --- | --- | --- |"], []
    for number, (name, source, caption) in enumerate(FIGURES, 1):
        if not Path(source).exists():
            missing.append(source)
            continue
        destination = target/f"{number:02d}-{name}.png"
        shutil.copyfile(source, destination)
        lines.append(f"| {number} | {destination.name} | {caption} | `{source}` |")
    if missing:
        lines += ["", "Missing (run the generating script first):", *[f"- `{m}`" for m in missing]]
    (target/"index.md").write_text("\n".join(lines)+"\n", encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
