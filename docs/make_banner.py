#!/usr/bin/env python3
"""Generate docs/banner.svg: the AutoAPMS logo (inlined) next to the Nav2 integration title.

GitHub does not load external resources in SVG images, so the logo is embedded.

Usage: python3 docs/make_banner.py [path/to/autoapms_logo.svg]
Without an argument the logo is downloaded from the AutoAPMS guide.
"""
import pathlib
import re
import sys
import urllib.request

LOGO_URL = 'https://autoapms.github.io/auto-apms-guide/logo/autoapms_logo.svg'
OUT = pathlib.Path(__file__).resolve().parent / 'banner.svg'

if len(sys.argv) > 1:
    logo = pathlib.Path(sys.argv[1]).read_text()
else:
    logo = urllib.request.urlopen(LOGO_URL).read().decode()
logo = re.sub(r'<\?xml[^>]*\?>', '', logo)
logo = re.sub(r'<metadata.*?</metadata>', '', logo, flags=re.S)
logo = re.sub(r'<sodipodi:namedview.*?(/>|</sodipodi:namedview>)', '', logo, flags=re.S)
logo = re.sub(r'<text\b.*?</text>', '', logo, flags=re.S)  # hidden font-based copies of the wordmark
logo = re.sub(r'\s(inkscape|sodipodi):[\w-]+="[^"]*"', '', logo)
logo = re.sub(r'-inkscape-[\w-]+:[^;"]*;?', '', logo)
logo = re.sub(r'\s+', ' ', logo)
# nested svg placed in the banner
logo = re.sub(r'<svg\b[^>]*>', '<svg x="56" y="88" width="520" height="145" viewBox="0 0 2338.641 650.87138" preserveAspectRatio="xMidYMid meet">', logo, count=1)
# prefix ids so they cannot clash with the banner's own ids
ids = set(re.findall(r'\sid="([^"]+)"', logo))
for i in sorted(ids, key=len, reverse=True):
    logo = re.sub(r'(\sid=")' + re.escape(i) + '"', r'\1logo-' + i + '"', logo)
    logo = re.sub(r'url\(#' + re.escape(i) + r'\)', 'url(#logo-' + i + ')', logo)
    logo = re.sub(r'href="#' + re.escape(i) + '"', 'href="#logo-' + i + '"', logo)
banner = f'''<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="1280" height="320" viewBox="0 0 1280 320">
  <defs>
    <linearGradient id="bg" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0" stop-color="#0d1117"/>
      <stop offset="1" stop-color="#141c2b"/>
    </linearGradient>
    <linearGradient id="accent" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0" stop-color="#c2387a"/>
      <stop offset="1" stop-color="#22a6b8"/>
    </linearGradient>
    <linearGradient id="accent-title" gradientUnits="userSpaceOnUse" x1="668" y1="0" x2="1130" y2="0">
      <stop offset="0" stop-color="#e0508f"/>
      <stop offset="1" stop-color="#2ec4d6"/>
    </linearGradient>
    <clipPath id="card"><rect x="1" y="1" width="1278" height="318" rx="24"/></clipPath>
    <pattern id="bits" width="40" height="40" patternUnits="userSpaceOnUse">
      <circle cx="4" cy="4" r="1.6" fill="#ffffff" fill-opacity="0.07"/>
    </pattern>
  </defs>
  <rect x="1" y="1" width="1278" height="318" rx="24" fill="url(#bg)" stroke="#2b3648" stroke-width="2"/>
  <rect x="640" y="1" width="638" height="318" rx="24" fill="url(#bits)"/>
  <rect x="1" y="306" width="1278" height="14" fill="url(#accent)" opacity="0.85" clip-path="url(#card)"/>
  {logo}
  <rect x="628" y="92" width="3" height="136" rx="1.5" fill="url(#accent)"/>
  <g font-family="'Segoe UI', 'Helvetica Neue', Helvetica, Arial, sans-serif">
    <text x="668" y="150" font-size="60" font-weight="700" fill="url(#accent-title)" letter-spacing="-1">Nav2 Navigators</text>
    <text x="670" y="196" font-size="24" fill="#94a3b8">AutoAPMS behaviors inside the Nav2 BT Navigator</text>
    <g font-size="16" fill="#e2e8f0">
      <rect x="668" y="222" width="168" height="32" rx="16" fill="#c2387a" fill-opacity="0.28"/>
      <text x="752" y="243" text-anchor="middle">NavigateToPose</text>
      <rect x="848" y="222" width="170" height="32" rx="16" fill="#7a6aa0" fill-opacity="0.32"/>
      <text x="933" y="243" text-anchor="middle">Any behavior</text>
      <rect x="1030" y="222" width="160" height="32" rx="16" fill="#22a6b8" fill-opacity="0.28"/>
      <text x="1110" y="243" text-anchor="middle">Nav2 BT nodes</text>
    </g>
  </g>
</svg>
'''
OUT.write_text(banner)
print(f'wrote {OUT} ({len(banner)} bytes)')
