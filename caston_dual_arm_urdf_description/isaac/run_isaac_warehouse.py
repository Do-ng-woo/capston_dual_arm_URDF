"""Isaac Sim 6.3 demo: CASTON waves both arms in NVIDIA's small warehouse."""
from pathlib import Path
import traceback

HERE = Path(__file__).resolve().parent
WAREHOUSE = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/6.3/Isaac/Environments/Simple_Warehouse/warehouse.usd"
)
JOINTS = "/World/CASTON/Joints/"
DT = 1 / 120
PERIOD = 8.0


def run():
    from isaacsim import SimulationApp

    app = SimulationApp({
        "headless": False,
        "multi_gpu": False,
        "renderer": "RealTimePathTracing",
        "width": 960,
        "height": 540,
        "window_width": 1120,
        "window_height": 740,
    })
    try:
        from demo_isaac_warehouse import simulate
        simulate(app, HERE, WAREHOUSE, JOINTS, DT, PERIOD, headless=False)
    except Exception:
        traceback.print_exc()
        app.close(exit_code=1)
        raise
    finally:
        if app.is_running():
            app.close()


if __name__ == "__main__":
    run()
