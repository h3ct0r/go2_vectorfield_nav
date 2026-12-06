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
"""Sphinx extension: the ``clip`` directive, a recording as a looping, muted video.

The recordings in ``docs/_static/media`` (``docs/tools``, see the development guide) are
``<name>.mp4`` with the poster ``<name>.jpg``. In MyST::

    ```{clip} cave
    :alt: The Go2 walks through the cave
    :class: g2-split
    ```

renders ``<video autoplay loop muted playsinline>`` with the JPEG as its poster and as the image of
browsers without video (vectorfield_nav2's directive, without its GIF fallback). ``:controls:`` adds
the player's controls. A missing file is a warning, so ``sphinx-build -W`` fails on a clip that was
not recorded.
"""

import html
from pathlib import Path

from docutils import nodes
from docutils.parsers.rst import directives
from sphinx.util import logging
from sphinx.util.docutils import SphinxDirective

MEDIA_DIR = Path(__file__).resolve().parents[1] / '_static' / 'media'

logger = logging.getLogger(__name__)


class ClipDirective(SphinxDirective):
    """``{clip} <name>``: options ``alt``, ``class`` (extra classes) and ``controls``."""

    required_arguments = 1
    option_spec = {
        'alt': directives.unchanged,
        'class': directives.class_option,
        'controls': directives.flag,
    }

    def run(self):
        """Return the video as a raw HTML node."""
        name = self.arguments[0]
        missing = [f'media/{name}.{s}' for s in ('mp4', 'jpg') if not (MEDIA_DIR / f'{name}.{s}').is_file()]
        if missing:
            logger.warning(
                'clip %s: %s missing from docs/_static',
                name,
                ', '.join(missing),
                location=(self.env.docname, self.lineno),
            )
            return []
        # Pages are <docname>.html (the html builder): climb to the root for _static.
        src = '../' * self.env.docname.count('/') + f'_static/media/{name}'
        alt = html.escape(self.options.get('alt', name.replace('_', ' ')), quote=True)
        classes = ' '.join(['vf-clip', *self.options.get('class', [])])
        controls = ' controls' if 'controls' in self.options else ''
        markup = (
            f'<video class="{classes}" autoplay loop muted playsinline{controls} '
            f'preload="metadata" poster="{src}.jpg" aria-label="{alt}">'
            f'<source src="{src}.mp4" type="video/mp4">'
            f'<img src="{src}.jpg" alt="{alt}" loading="lazy">'
            '</video>'
        )
        return [nodes.raw('', markup, format='html')]


def setup(app):
    """Register the directive."""
    app.add_directive('clip', ClipDirective)
    return {'parallel_read_safe': True, 'parallel_write_safe': True}
