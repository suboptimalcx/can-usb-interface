"""Lets `python -m canlink ...` work like the `canlink` command."""
import sys

from .cli import main

sys.exit(main())
