"""Top-level package for cr_reach_flow.

This extends the package search path so editable installs can combine Python
sources from `src/` with compiled extensions installed to `site-packages`.
"""

from pkgutil import extend_path

__path__ = extend_path(__path__, __name__)

