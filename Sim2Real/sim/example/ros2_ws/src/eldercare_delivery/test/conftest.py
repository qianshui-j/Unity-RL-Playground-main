"""Load application source while using the installed SDK/native bindings."""

from pathlib import Path
import sys

package = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(package))
