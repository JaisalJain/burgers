"""``python -m burgers`` is the same as the ``burgers`` command."""
import sys

from burgers.cli import main

sys.exit(main())
