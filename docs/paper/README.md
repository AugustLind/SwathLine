# MarginNav preprint

[Read the PDF](marginnav.pdf). The manuscript covers the SwathLine local planner, a deterministic selector comparison, and preliminary Gazebo pilots.

## Build the manuscript

From this directory, run the following with pdfLaTeX, the standard LaTeX graphics and math packages, PGF/TikZ, and IEEEtran installed. IEEEtran is part of `texlive-publishers` on Debian and Ubuntu.

```sh
pdflatex -halt-on-error marginnav.tex
pdflatex -halt-on-error marginnav.tex
```

## Regenerate the offline results

With a C++17-capable `g++`, Python 3.10 or later, NumPy, and Matplotlib installed, run:

```sh
python3 generate_figures.py
```

The script builds the checked-in planner and a progress-only variant in a temporary directory. It writes the paired offline measurements to `fixture_sweep.csv` and the vector plots to `figures/`. The pilot plot uses the historical summary values documented in the [MarginNav guide](../margin-nav.md).
