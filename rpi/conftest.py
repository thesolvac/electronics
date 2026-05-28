import pathlib
import sys

# Make the `autoproject` package importable when running pytest from anywhere.
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
