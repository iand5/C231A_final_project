"""
Build summary.pdf and report.pdf in this folder.

    pip install markdown                                   # once
    python reports/rising_sinking_air/build_pdfs.py

report.pdf is docs/rising_sinking_air.md, rendered: edit the note, not the PDF. summary.pdf is
summary.html. Both are printed with headless Google Chrome and styled by pdf.css. The figures come
from `python -m analysis.bump_figures`.
"""
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
NOTE = HERE.parents[1] / "docs" / "rising_sinking_air.md"
CHROME = ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "google-chrome", "chromium",
          "chromium-browser"]


def chrome():
    for c in CHROME:
        if Path(c).exists() or shutil.which(c):
            return c
    sys.exit("Google Chrome (or Chromium) is needed to print the PDFs")


def report_html():
    """The findings note as one HTML page."""
    import markdown
    text = NOTE.read_text(encoding="utf-8")
    text = text.replace("../reports/rising_sinking_air/figures/", "figures/")
    title, rest = text.split("\n", 1)
    byline, rest = rest.strip().split("\n", 1)
    # The note's first paragraph says "this note"; in the PDF it is the report.
    body = markdown.markdown(rest, extensions=["tables", "fenced_code", "sane_lists"])
    body = re.sub(r'<a href="[^"]*">(.*?)</a>', r"\1", body)        # links to repo files: keep the text
    return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Rising and sinking air: report</title>
<link rel="stylesheet" href="pdf.css"></head>
<body class="report">
<h1>{title.lstrip('# ').replace(': findings', ': what the energy MPC does in one column of vertical wind, and why')}</h1>
<p class="byline">{markdown.markdown(byline)[3:-4]}</p>
{body}
</body></html>
"""


def print_pdf(html, pdf):
    subprocess.run([chrome(), "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                    f"--print-to-pdf={pdf}", html.as_uri()], check=True, capture_output=True)
    print("wrote", pdf)


def main():
    report = HERE / "report.html"
    report.write_text(report_html(), encoding="utf-8")
    print_pdf(report, HERE / "report.pdf")
    report.unlink()                                  # generated: the source is the note
    print_pdf(HERE / "summary.html", HERE / "summary.pdf")


if __name__ == "__main__":
    main()
