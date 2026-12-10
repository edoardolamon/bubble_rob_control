# Copyright 2026 University of Trento
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the University of Trento nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


# docs/conf.py -- Sphinx configuration, used by:
#   sphinx-build -W --keep-going -b html docs docs/_build/html   (from the repository root)
# Run `doxygen docs/Doxyfile` first: Breathe reads Doxygen's XML.

project = 'bubble_rob_control'
author = 'SDCR course, University of Trento'
copyright = '2026, University of Trento'  # noqa: A001 (the name Sphinx reads)

extensions = ['breathe', 'myst_parser']

# Breathe: where Doxygen wrote its XML (relative to this folder)
breathe_projects = {'bubble_rob_control': '_build/doxygen/xml'}
breathe_default_project = 'bubble_rob_control'

# MyST: pages are Markdown; ```{directive} blocks call Sphinx directives
source_suffix = {'.md': 'markdown'}
myst_heading_anchors = 3   # GitHub-style #section links inside the Markdown pages

exclude_patterns = ['_build']

html_theme = 'sphinx_rtd_theme'
html_title = 'bubble_rob_control'
