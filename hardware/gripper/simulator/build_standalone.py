"""Wrap page_body.html (the Artifact page) into a standalone index.html for any static host."""
import pathlib
here = pathlib.Path(__file__).parent
body = (here / "page_body.html").read_text(encoding="utf8")
cut = body.index('<div class="wrap">')
head, rest = body[:cut], body[cut:]
html = ('<!doctype html>\n<html lang="en">\n<head>\n<meta charset="utf-8">\n'
        '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">\n'
        '<meta name="description" content="Interactive physics simulation of the PeraBot single-servo tendon gripper.">\n'
        + head + '<style>html{color-scheme:light}body{margin:0}[hidden]{display:none!important}</style>\n</head>\n<body>\n'
        + rest + '\n</body>\n</html>\n')
(here / "index.html").write_text(html, encoding="utf8")
print("index.html", len(html), "bytes")
