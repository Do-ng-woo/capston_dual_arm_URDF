"""Run one wave cycle via Kit's --exec with isaac/physics_only.kit."""
from pathlib import Path
import sys
import traceback

import omni.kit.app

sys.path.insert(0, str(Path(__file__).resolve().parent))

from demo_isaac_warehouse import simulate
from run_isaac_warehouse import DT, HERE, JOINTS, PERIOD, WAREHOUSE

app = omni.kit.app.get_app()
try:
    simulate(app, HERE, WAREHOUSE, JOINTS, DT, PERIOD, headless=True)
except Exception:
    traceback.print_exc()
    app.post_quit(1)
else:
    app.post_quit(0)
