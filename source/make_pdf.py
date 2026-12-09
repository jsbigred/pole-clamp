"""README.md -> Pole Clamp Guide.pdf (a PDF can't play the GIFs, so it gets the four-picture versions).

Needs:  python -m pip install markdown, and Google Chrome
"""
import re
import subprocess
import tempfile
from pathlib import Path

import markdown

ROOT = Path(__file__).resolve().parent.parent
CSS = """@page{size:letter;margin:14mm} body{font:11.5pt/1.4 Arial,sans-serif;color:#111} h1{font-size:22pt;margin:0 0 6pt} h2{font-size:17pt;margin:14pt 0 4pt;border-bottom:1.5px solid #bbb;break-after:avoid}
img{max-width:100%;max-height:92mm;display:block;margin:4pt auto} p{margin:5pt 0} p:has(img){break-inside:avoid} table{border-collapse:collapse} td,th{border:1px solid #bbb;padding:3pt 8pt;text-align:left} li{margin:2pt 0} h3{break-after:avoid}
#simple-version,#jaw-and-pin-versions{break-before:page}"""
text = (ROOT / "README.md").read_text(encoding="utf-8").split("## Change something")[0].replace("how-it-works.gif", "how-it-works.png")
text = re.sub(r"(?<!!)\[([^\]]*)\]\((?!#)[^)]*\)", r"\1", text)        # links to files would carry this PC's folder names
html = markdown.markdown(text, extensions=["tables", "toc"]).replace('src="', f'src="{ROOT.as_uri()}/')
with tempfile.TemporaryDirectory() as t:
    page = Path(t) / "guide.html"
    page.write_text(f'<meta charset="utf-8"><title>Pole clamp guide</title><style>{CSS}</style>{html}', encoding="utf-8")
    subprocess.run([r"C:\Program Files\Google\Chrome\Application\chrome.exe", "--headless", "--disable-gpu", "--allow-file-access-from-files", "--no-pdf-header-footer", f"--user-data-dir={t}/p",
                    f"--print-to-pdf={ROOT / 'Pole Clamp Guide.pdf'}", page.as_uri()], check=True, capture_output=True, timeout=90)
