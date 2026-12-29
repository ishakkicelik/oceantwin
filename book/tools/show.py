"""Make one picture of several figures, to look at them. python tools/show.py <target.png> name name ..."""
import sys
from pathlib import Path
import fitz
from PIL import Image
import subprocess, os
here = Path(__file__).resolve().parents[1] / 'figures'
target = Path(sys.argv[1])
rows = []
html = '<body style="margin:0;background:#fff">' + ''.join(f'<div style="display:inline-block;margin:4px;vertical-align:top"><img style="width:133mm" src="{next(p for e in ("svg", "png", "jpg") if (p := here / f"{n}.{e}").exists()).as_uri()}"><br><small>{n}</small></div>' for n in sys.argv[2:]) + '</body>'
page = target.with_suffix('.html')
page.write_text(html, encoding='utf-8')
n = (len(sys.argv) - 1) // 2
subprocess.run([r'C:\Program Files\Google\Chrome\Application\chrome.exe', '--headless=new', '--disable-gpu', '--allow-file-access-from-files', '--force-device-scale-factor=1.5',
                f'--user-data-dir={target.parent / "chrome2"}', f'--window-size=1040,{max(n, 1) * 290 + 20}', f'--screenshot={target}', page.as_uri()], capture_output=True, timeout=120)
print(target, Image.open(target).size)
