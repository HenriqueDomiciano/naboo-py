import os
import sys

sys.path.insert(0, os.path.abspath("../src"))

project = "naboo-py"
extensions = [
    "sphinx.ext.autodoc",
    "sphinx.ext.napoleon",
    "sphinx.ext.viewcode",
]