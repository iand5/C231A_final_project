"""
Build report.pdf in this folder from report.md (edit the Markdown, not the PDF).

    pip install markdown                      # once
    python reports/archive/custom/build_pdf.py

Printed with headless Google Chrome (or Edge) and styled by pdf.css, as in Landon's
reports/rising_sinking_air/build_pdfs.py. The figures come from `python -m experiments.custom.figures`.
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
    text = (HERE / "report.md").read_text(encoding="utf-8")
    title, rest = text.split("\n", 1)
    byline, rest = rest.strip().split("\n", 1)
    body = markdown.markdown(rest, extensions=["tables", "fenced_code", "sane_lists"])
    body = re.sub(r'<a href="[^"]*">(.*?)</a>', r"\1", body)
    body = re.sub(r"<p><em>((?:Table|Figure) \d)", r'<p class="cap"><em>\1', body)    # captions
    return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>Custom wind: report</title>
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
    html.unlink()                                   # generated: the source is report.md
    print("wrote", pdf)


if __name__ == "__main__":
    main()
