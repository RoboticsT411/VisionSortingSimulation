"""Gives every page file a new version tag (?v=...), so browsers load the new files after an update
instead of mixing old cached ones with new ones. Run it before every push:  python bump_version.py"""
import re
import time
from pathlib import Path

V = time.strftime("%Y%m%d-%H%M%S")
HERE = Path(__file__).resolve().parent
RULES = {
    "index.html": [(r'src="app\.js(\?v=[^"]*)?"', f'src="app.js?v={V}"')],
    "app.js": [(r"from '\./(scene|real|ui)\.js(\?v=[^']*)?'", lambda m: f"from './{m.group(1)}.js?v={V}'"),
               (r"new Worker\('worker\.js(\?v=[^']*)?'", f"new Worker('worker.js?v={V}'"),
               (r"fetch\('py/bundle\.json(\?v=[^']*)?'\)", f"fetch('py/bundle.json?v={V}')"),
               (r"fetch\(`project/\$\{PACKAGE\}\.json(\?v=[^`]*)?`\)", f"fetch(`project/${{PACKAGE}}.json?v={V}`)")],
    "real.js": [(r"from '\./(scene|followers)\.js(\?v=[^']*)?'", lambda m: f"from './{m.group(1)}.js?v={V}'")],
    "ui.js": [(r"from '\./scene\.js(\?v=[^']*)?'", f"from './scene.js?v={V}'")],
    "scene.js": [(r"from '\./arm\.js(\?v=[^']*)?'", f"from './arm.js?v={V}'")],
}
for name, rules in RULES.items():
    p = HERE / name
    text = p.read_text(encoding="utf-8")
    for pat, rep in rules:
        text = re.sub(pat, rep, text)
    p.write_text(text, encoding="utf-8")
print("version", V)
