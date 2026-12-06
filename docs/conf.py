# Copyright 2026 Héctor Azpúrua
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Sphinx configuration of the documentation site (https://h3ct0r.github.io/go2_vectorfield_nav/).

    pip install -r docs/requirements.txt
    sphinx-build -W --keep-going -b html docs docs/_build/html

The pages in docs/ are also read on GitHub, and some of the README's sections appear on the site
through MyST's include directive. Links that leave docs/ (to the sources, the README) are rewritten
here at build time: to the README's section on this site, or to the file on GitHub.
"""

import os
import re
import sys
from pathlib import Path

DOCS_DIR = Path(__file__).resolve().parent
REPO_ROOT = DOCS_DIR.parent
sys.path.insert(0, str(DOCS_DIR / '_ext'))

# -- Project ------------------------------------------------------------------

project = 'go2_vectorfield_nav'
author = 'Héctor Azpúrua'
copyright = '2026, Héctor Azpúrua'
language = 'en'

# -- General ------------------------------------------------------------------

extensions = [
    'myst_parser',
    'sphinx.ext.githubpages',
    'sphinx_design',
    'sphinx_copybutton',
    'sphinxcontrib.mermaid',
    # _ext/clips.py: the `clip` directive (the recordings in _static/media).
    'clips',
]

root_doc = 'index'
source_suffix = {'.md': 'markdown'}
exclude_patterns = ['_build', '_ext', 'tools', '**/.DS_Store']

# -- MyST ---------------------------------------------------------------------

myst_enable_extensions = ['colon_fence', 'deflist', 'attrs_inline']
myst_heading_anchors = 3
# ```mermaid fences (rendered on GitHub too) become sphinxcontrib-mermaid diagrams.
myst_fence_as_directive = ['mermaid']

# -- HTML ---------------------------------------------------------------------

REPOSITORY_URL = 'https://github.com/h3ct0r/go2_vectorfield_nav'

# GitHub's mark (Octicons mark-github, MIT) for the footer.
GITHUB_ICON = (
    '<svg stroke="currentColor" fill="currentColor" stroke-width="0" viewBox="0 0 16 16">'
    '<path fill-rule="evenodd" d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17'
    '.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15'
    '-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78'
    '-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64'
    '-.18 1.32-.27 2-.27.68 0 1.36.09 2 .27 1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51'
    '.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2'
    ' 0 .21.15.46.55.38A8.013 8.013 0 0 0 16 8c0-4.42-3.58-8-8-8z"></path></svg>'
)

html_theme = 'furo'
html_title = 'go2_vectorfield_nav'
html_baseurl = 'https://h3ct0r.github.io/go2_vectorfield_nav/'
# custom.css styles the landing page and the clips; clips.js plays a clip only while it is on
# screen; sidebar.js keeps the navigation's scroll position from page to page.
html_static_path = ['_static']
html_css_files = ['custom.css']
html_js_files = [('clips.js', {'defer': 'defer'}), ('sidebar.js', {'defer': 'defer'})]
html_theme_options = {
    'source_repository': f'{REPOSITORY_URL}/',
    'source_branch': 'main',
    'source_directory': 'docs/',
    'navigation_with_keys': True,
    # The blue of Nav2's global plan in the clips; lighter on the dark background.
    'light_css_variables': {
        'color-brand-primary': '#1f5fbf',
        'color-brand-content': '#1f5fbf',
        'color-brand-visited': '#1f5fbf',
    },
    'dark_css_variables': {
        'color-brand-primary': '#6ea8ff',
        'color-brand-content': '#6ea8ff',
        'color-brand-visited': '#6ea8ff',
    },
    'footer_icons': [
        {'name': 'GitHub', 'url': REPOSITORY_URL, 'html': GITHUB_ICON, 'class': ''},
    ],
}

# -- Links that leave docs/ ---------------------------------------------------

# The README's sections and the site page that holds each.
README_SECTIONS = {
    'requirements': 'getting_started.md#requirements',
    'quick-start': 'getting_started.md#quick-start',
    'usage': 'getting_started.md#usage',
    'keyboard-teleoperation': 'teleop.md',
    'running-on-the-real-go2': 'real_robot.md',
    'environments': 'environments.md',
    'stairs': 'stairs.md',
    'architecture': 'architecture.md',
    'validation': 'validation.md',
    'documentation': 'index.md',
    'roadmap': 'index.md',
    'license': 'index.md',
}
LINK = re.compile(r'\]\(([^)\s]+)\)')


def rewrite_links(text, source_dir, page_dir):
    """Rewrite the Markdown links of text, read from source_dir, for a page in page_dir (both relative to the root).

    Links into docs/ stay relative (to the page); links to the README go to the page holding the section;
    other files of the repository link to GitHub. Absolute URLs and a page's own anchors are left alone.
    """

    def page_link(page):
        return os.path.relpath(os.path.join('docs', page), page_dir)

    def replace(match):
        target = match.group(1)
        if re.match(r'[a-z]+:', target):
            return match.group(0)
        path, sep, anchor = target.partition('#')
        if not path:
            if source_dir == '' and anchor in README_SECTIONS:  # an anchor of the README, included here
                return f']({page_link(README_SECTIONS[anchor])})'
            return match.group(0)
        full = os.path.normpath(os.path.join(source_dir, path))
        if full == 'README.md':
            return f']({page_link(README_SECTIONS.get(anchor, "index.md"))})'
        if full == 'docs' or full.startswith('docs/'):
            return f']({os.path.relpath(full, page_dir)}{sep}{anchor})'
        return f']({REPOSITORY_URL}/blob/main/{full}{sep}{anchor})'

    return LINK.sub(replace, text)


ALERT = re.compile(r'^> \[!(NOTE|TIP|IMPORTANT|WARNING|CAUTION)\]\n((?:>.*\n?)*)', re.MULTILINE)
ADMONITION = {'NOTE': 'note', 'TIP': 'tip', 'IMPORTANT': 'important', 'WARNING': 'warning', 'CAUTION': 'caution'}


def convert_alerts(text):
    """Turn GitHub's alerts (> [!WARNING] ...) into MyST admonitions."""

    def replace(match):
        body = '\n'.join(line[2:] if line.startswith('> ') else line[1:] for line in match.group(2).splitlines())
        return f':::{{{ADMONITION[match.group(1)]}}}\n{body}\n:::\n'

    return ALERT.sub(replace, text)


def promote_headings(text, top=2):
    """Raise the Markdown headings of text (outside code blocks) so that the highest is level top."""
    lines, fence, levels = text.split('\n'), None, []
    for line in lines:
        mark = re.match(r'(`{3,}|~{3,})', line.lstrip())
        if mark:
            fence = None if fence and mark.group(1).startswith(fence) else (fence or mark.group(1))
        elif fence is None and (heading := re.match(r'(#{1,6}) ', line)):
            levels.append(len(heading.group(1)))
    shift = min(levels) - top if levels else 0
    if shift <= 0:
        return text
    fence, out = None, []
    for line in lines:
        mark = re.match(r'(`{3,}|~{3,})', line.lstrip())
        if mark:
            fence = None if fence and mark.group(1).startswith(fence) else (fence or mark.group(1))
        elif fence is None and re.match(r'#{1,6} ', line):
            line = line[shift:]
        out.append(line)
    return '\n'.join(out)


def _source_read(app, docname, source):
    page_dir = os.path.dirname(os.path.join('docs', docname))
    source[0] = convert_alerts(rewrite_links(source[0], page_dir, page_dir))


# A README section shown on the site: between <!-- site:NAME --> and <!-- site:NAME-end -->.
REGION = re.compile(r'(<!-- site:([a-z-]+) -->\n)(.*?)(<!-- site:\2-end -->)', re.DOTALL)


def _include_read(app, relative_path, parent_docname, content):
    source_dir = os.path.dirname(os.path.relpath(app.srcdir / relative_path, REPO_ROOT))
    # MyST passes the parent's file name without folders: the pages that include are all in docs/
    page_dir = 'docs'
    text = convert_alerts(rewrite_links(content[0], source_dir, page_dir))
    # each region's headings start at level 2, under the page's own title
    content[0] = REGION.sub(lambda m: m.group(1) + promote_headings(m.group(3)) + m.group(4), text)


def setup(app):
    """Connect the link rewriting."""
    app.connect('source-read', _source_read)
    app.connect('include-read', _include_read)
