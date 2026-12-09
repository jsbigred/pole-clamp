"""README.md and JAW-AND-PIN.md -> PDF guides (a PDF can't play the GIF, so it gets the four-picture version).

Needs:  python -m pip install markdown, and Google Chrome
"""
import subprocess
import tempfile
from pathlib import Path

import markdown

HERE = Path(__file__).resolve().parent
CSS = """@page{size:letter;margin:14mm} body{font:11.5pt/1.4 Arial,sans-serif;color:#111} h1{font-size:22pt;margin:0 0 6pt} h2{font-size:15pt;margin:14pt 0 4pt;border-bottom:1.5px solid #bbb;break-after:avoid}
img{max-width:100%;max-height:92mm;display:block;margin:4pt auto} p{margin:5pt 0} p:has(img){break-inside:avoid} table{border-collapse:collapse} td,th{border:1px solid #bbb;padding:3pt 8pt;text-align:left} li{margin:2pt 0} h3{break-after:avoid}"""
for src, out in (("README.md", "Pole Clamp Guide.pdf"), ("JAW-AND-PIN.md", "Pole Clamp Guide - jaw and pin.pdf")):
    html = markdown.markdown((HERE / src).read_text(encoding="utf-8").replace("how-it-works.gif", "how-it-works.png"), extensions=["tables"])
    with tempfile.TemporaryDirectory() as t:
        page = Path(t) / "guide.html"
        page.write_text(f'<meta charset="utf-8"><base href="{HERE.as_uri()}/"><title>Pole clamp guide</title><style>{CSS}</style>{html}', encoding="utf-8")
        subprocess.run([r"C:\Program Files\Google\Chrome\Application\chrome.exe", "--headless", "--disable-gpu", "--allow-file-access-from-files", "--no-pdf-header-footer", f"--user-data-dir={t}/p",
                        f"--print-to-pdf={HERE / out}", page.as_uri()], check=True, capture_output=True, timeout=90)
