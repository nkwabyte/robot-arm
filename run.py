#!/usr/bin/env python3
"""FEF-AI 4SD robot - main program.

  python run.py                       real robot: camera + Arduino + arm + web control page (starts in MANUAL mode)
  python run.py --simulate            no hardware: virtual arena, same code paths (try this first)
  python run.py --simulate --autostart --bottles 4
  python run.py --webots              3D simulation: start Webots first (tools/sim/run_webots.sh), or use scripts/ops/webots_sim.sh
  python run.py --console             also accept typed commands in this terminal ("turn left", "pick bottle 5")
  python run.py --display             show the annotated camera in a local window (q quits)

Open the printed link from a phone or PC.  For access from the internet use scripts/start_tunnel.sh.
"""
import argparse
import logging
import logging.handlers
import signal
import socket
import sys
import time

from main.app import Robot
from main.core.settings import load_config
from main.interface.voice import ConsoleInput
from main.interface.webapp import WebServer


def lan_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "localhost"


def setup_logging(cfg):
    """Console + rotating file (data/logs/robot.log, 5 x 2 MB): the record to read after a field run."""
    from main.core.settings import resolve
    path = resolve(cfg, "data/logs/robot.log")
    path.parent.mkdir(parents=True, exist_ok=True)
    fmt = logging.Formatter("%(asctime)s %(levelname)-7s %(name)s: %(message)s")
    fh = logging.handlers.RotatingFileHandler(path, maxBytes=2_000_000, backupCount=5)
    fh.setFormatter(fmt)
    root = logging.getLogger("fef4sd")
    root.setLevel(logging.INFO)
    root.addHandler(fh)
    logging.getLogger("werkzeug").setLevel(logging.WARNING)     # no access-log line per dashboard poll


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="path to config.json (default: ./config.json)")
    ap.add_argument("--simulate", action="store_true", help="run without hardware in a simulated arena")
    ap.add_argument("--webots", nargs="?", const="127.0.0.1", metavar="HOST",
                    help="drive the Webots 3D simulation (running on HOST, default this machine) with the real code paths")
    ap.add_argument("--bottles", type=int, default=5, help="(simulation) number of bottles")
    ap.add_argument("--seed", type=int, default=1, help="(simulation) random layout seed")
    ap.add_argument("--speed", type=float, default=30.0, help="(simulation) time acceleration factor")
    ap.add_argument("--autostart", action="store_true", help="switch to AUTO and start the mission immediately")
    ap.add_argument("--no-web", action="store_true", help="do not start the web control page")
    ap.add_argument("--port", type=int, help="web port (default from config: 8080)")
    ap.add_argument("--token", help="access code for the web page (default: random each start)")
    ap.add_argument("--camera", help="camera index, video file, or images:<folder> (overrides config)")
    ap.add_argument("--console", action="store_true", help="accept typed commands on stdin")
    ap.add_argument("--display", action="store_true", help="show an OpenCV window with the annotated camera")
    ap.add_argument("--duration", type=float, help="exit after this many seconds (for tests)")
    args = ap.parse_args()

    ov = {}
    if args.port:
        ov["web"] = {"port": args.port}
    if args.token:
        ov.setdefault("web", {})["token"] = args.token
    if args.camera:
        ov["camera"] = {"source": args.camera}
    cfg = load_config(args.config, ov)
    setup_logging(cfg)

    print("Starting FEF-AI 4SD robot" + (" (SIMULATION)" if args.simulate else " (WEBOTS)" if args.webots else "")
          + " ...", flush=True)
    robot = Robot(cfg, simulate=args.simulate, sim_bottles=args.bottles, sim_seed=args.seed, sim_speed=args.speed,
                  webots=args.webots)

    web = None
    if not args.no_web and cfg["web"]["enabled"]:
        web = WebServer(robot)
        web.start()
        port = cfg["web"]["port"]
        print(f"\n  Control page:  http://{lan_ip()}:{port}/?t={cfg['web']['token']}")
        print(f"  Access code :  {cfg['web']['token']}   (keep it private; it is the password)\n", flush=True)
    robot.voice.start()
    if args.console:
        ConsoleInput(lambda text: print(" ->", robot.handle_text(text, "cli"), flush=True)).start()
        print("Type commands, e.g. 'turn left', 'forward 30 cm', 'pick bottle 5', 'stop', 'auto', 'start'.", flush=True)

    stop = {"flag": False}

    def on_signal(*_):
        stop["flag"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    if args.autostart:
        print(robot.ctrl.request({"type": "mission", "op": "start"}, "cli"), flush=True)

    t0 = time.time()
    try:
        if args.display:
            import cv2
            from main.vision import annotate
            while not stop["flag"]:
                obs, frame = robot.feed.latest(), robot.feed.frame
                if obs is not None and frame is not None:
                    cv2.imshow("FEF-AI 4SD (q to quit)", annotate(frame, obs, robot.feed.overlay()))
                if cv2.waitKey(30) & 0xFF == ord("q"):
                    break
                if args.duration and time.time() - t0 > args.duration:
                    break
        else:
            while not stop["flag"]:
                time.sleep(0.2)
                if args.duration and time.time() - t0 > args.duration:
                    break
    finally:
        print("\nShutting down: stopping motors ...", flush=True)
        if web:
            web.stop()
        robot.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
