# Building the uniform-wind PDFs

Inputs: `figures/*.png`, `summary.csv`, `failures_by_tolerance.csv` (from `python -m analysis.uniform_wind_figures`)
and `tables/*.tex`. The tables are written from `results/open_questions/` (the Q1-Q7 and why CSVs, and the cached
Q1 flight logs) by:

    python reports/uniform_wind/tables.py

Run it from the repo root. It also prints the numbers quoted in the text that are in no table.

Then build each PDF with MiKTeX `pdflatex`, run twice so the references resolve:

    cd reports/uniform_wind
    pdflatex -interaction=nonstopmode report.tex
    pdflatex -interaction=nonstopmode report.tex
    pdflatex -interaction=nonstopmode summary.tex
    pdflatex -interaction=nonstopmode summary.tex

This was built with MiKTeX 25.12, installed per user at
`C:/Users/leema/AppData/Local/Programs/MiKTeX/miktex/bin/x64/pdflatex.exe`, with automatic package install on.
It uses these packages: geometry, fontenc, lmodern, graphicx, booktabs, amsmath, caption, float, placeins,
hyperref, array and tcolorbox. The `.aux`, `.log` and `.out` files are build output and are not committed.

The full pipeline that regenerates the flights is in Section 5 of `report.pdf`.
