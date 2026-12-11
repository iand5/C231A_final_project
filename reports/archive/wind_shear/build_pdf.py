"""
Build report.pdf in this folder from docs/archive/wind_shear.md (edit the Markdown, not the PDF).

    pip install markdown                      # once
    python reports/archive/wind_shear/build_pdf.py

Dillon's reports/custom/build_pdf.py, pointed at the case doc. Printed with headless Google Chrome (or
Edge) and styled by pdf.css. The figures come from `python -m experiments.shear.figures`.
"""
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BROWSERS = [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
            r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
            r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
            "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
            "google-chrome", "chromium", "chromium-browser"]


def browser():
    for c in BROWSERS:
        if Path(c).exists() or shutil.which(c):
            return c
    sys.exit("Google Chrome, Chromium or Edge is needed to print the PDF")


def report_html():
    import markdown
    text = (HERE.parents[2] / "docs" / "archive" / "wind_shear.md").read_text(encoding="utf-8")
    text = text.replace("../../reports/archive/wind_shear/", "")
    title, rest = text.split("\n", 1)
    byline, rest = rest.strip().split("\n", 1)
    body = markdown.markdown(rest, extensions=["tables", "fenced_code", "sane_lists"])
    body = re.sub(r'<a href="[^"]*">(.*?)</a>', r"\1", body)
    body = re.sub(r"<p><em>((?:Table|Figure) \d)", r'<p class="cap"><em>\1', body)    # captions
    return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Wind shear: report</title>
<link rel="stylesheet" href="pdf.css"></head>
<body class="report">
<h1>{title.lstrip('# ')}</h1>
<p class="byline">{markdown.markdown(byline)[3:-4]}</p>
{body}
</body></html>
"""


def main():
    html = HERE / "report.html"
    html.write_text(report_html(), encoding="utf-8")
    pdf = HERE / "report.pdf"
    subprocess.run([browser(), "--headless=new", "--disable-gpu", "--no-pdf-header-footer",
                    f"--print-to-pdf={pdf}", html.as_uri()], check=True, capture_output=True)
    html.unlink()                                   # generated: the source is docs/archive/wind_shear.md
    print("wrote", pdf)


if __name__ == "__main__":
    main()
