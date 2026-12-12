# Illustrated LaTeX report

[PROJECT_REPORT.tex](PROJECT_REPORT.tex) is the comprehensive report, with eight
publication figures in [figures/](figures/). The source includes its equations,
tables, hyperlinks, captions, and contents; there is no separate bibliography file.

## Build

From this directory, with a normal TeX Live or MiKTeX installation:

```bash
pdflatex -interaction=nonstopmode -halt-on-error PROJECT_REPORT.tex
pdflatex -interaction=nonstopmode -halt-on-error PROJECT_REPORT.tex
```

Alternatively, use `tectonic PROJECT_REPORT.tex`. In Overleaf, upload the source
and the `figures/` directory and set `PROJECT_REPORT.tex` as the main document.
The figures are included with the source: compiling does not require Python,
datasets, solver runs, or internet access once TeX packages are installed.

The report was successfully compiled with Tectonic 0.15.0. The resulting
[18-page PDF](PROJECT_REPORT.pdf) includes all eight figures. The rendered pages,
including the landscape benchmark table, were checked with Poppler.
The compiler and its downloaded TeX packages were kept in `/tmp`, outside the project.
The final compiled PDF is retained alongside the LaTeX source and figure inputs.

## Figures and provenance

| Figure | Evidence |
| --- | --- |
| `pipeline.pdf` | Schematic of the implemented workflow |
| `dataset-coverage.pdf` | Route manifest counts and modeled-building height provenance |
| `routes-and-buildings.pdf` | December verified trajectory arrays and OSM geometry |
| `continuous-separation.pdf` | All three baseline/coordinated trajectories and verifier minima |
| `motion-diagnostics.pdf` | Verified coordinated position, velocity and acceleration arrays |
| `scp-convergence.pdf` | Five selected-candidate SCP iterations and sample-refinement history |
| `newton-convergence.pdf` | December barrier-Newton traces against per-drone Clarabel references |
| `historical-sweeps.pdf` | November measurements retained in `../PROJECT_REPORT.md`; not rerun |

Building map data is © OpenStreetMap contributors, ODbL. Amazon location data is
CC BY-NC 4.0. The machine-readable December benchmark results are recorded in
[benchmark-audit.json](benchmark-audit.json).

To regenerate the figures from saved runs, from the repository root:

```bash
python scripts/solve_coordinated.py
python scripts/compare_easy_methods.py --skip-gradient
python scripts/build_report_figures.py
```

Use `--run`, `--methods`, and `--output` to select other directories. Generating the
figures needs the `viz` dependencies; compiling the existing report does not.
The figure builder reads the historical sweep table in the Markdown report, so
those values are not duplicated as hard-coded plot data.
