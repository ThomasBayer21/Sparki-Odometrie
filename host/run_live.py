#!/usr/bin/env python3
"""Live-Mapping mit Sparki: verbindet sich per Bluetooth/Serial (oder --sim) und baut die Karte auf.

Beispiele:
  python3 run_live.py --bt AA:BB:CC:DD:EE:FF            # direkter BT-Socket (Linux)
  python3 run_live.py --port /dev/rfcomm0              # klassisch via rfcomm
  python3 run_live.py --sim --headless --out map.png    # ohne Hardware testen
  python3 run_live.py --bt ... --teleop                 # per Tastatur fahren (w/s/a/d, Leertaste=Scan)
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from sparkimap.link import BTSocketTransport, Link, SerialTransport
from sparkimap.odometry import Calibration
from sparkimap.sim import open_sim
from sparkimap.slam import Slam
from sparkimap.viz import MapViz


def connect(args):
    if args.sim:
        t, robot = open_sim()
        return Link(t), robot
    if args.bt:
        return Link(BTSocketTransport(args.bt, timeout=0.2)), None
    return Link(SerialTransport(args.port, args.baud, timeout=0.2)), None


def load_calibration(args) -> Calibration:
    if args.cal and os.path.exists(args.cal):
        print(f"Kalibrierung geladen: {args.cal}")
        return Calibration.load(args.cal)
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")
    if os.path.exists(here):
        print(f"Kalibrierung geladen: {here}")
        return Calibration.load(here)
    print("WARN: keine calibration.json gefunden — nominelle Werte (siehe calibrate.py)")
    return Calibration()


def step_and_log(link, slam, viz, logf, l, r, speed):
    res = link.move(l, r, speed_pct=speed)
    if res is None:
        print("MOVE Timeout!")
        return
    slam.apply_move(*res)
    logf.write(json.dumps({"t": "move", "l": res[0], "r": res[1],
                           "pose": [slam.pose.x, slam.pose.y, slam.pose.theta]}) + "\n")
    viz.update()
    print(f"pose = ({slam.pose.x:+.2f}, {slam.pose.y:+.2f}, {math.degrees(slam.pose.theta):+6.1f} deg)")


def scan_and_log(link, slam, viz, logf, args):
    n = (args.scan_max - args.scan_min) // args.scan_step + 1
    print(f"Scan läuft: {n} Winkel x {args.samples} Messungen (dauert ca. {n * args.samples * 0.06:.0f} s) ...")
    scan = link.scan(args.scan_min, args.scan_max, args.scan_step, args.samples)
    if scan is None:
        print("SCAN Timeout!")
        return
    info = slam.apply_scan(scan)
    logf.write(json.dumps({"t": "scan", "a": scan.angles_deg, "r": scan.ranges_mm,
                           "pose": [slam.pose.x, slam.pose.y, slam.pose.theta],
                           "fitness": info["fitness"],
                           "loop": info["loop_closure"]}) + "\n")
    viz.update(scan)
    print(f"scan: {len(scan.ranges_mm)} Winkel, fitness={info['fitness']}, "
          f"loop_closure={info['loop_closure']}")


def run_demo(link, slam, viz, args, logf):
    """Demo-Fahrt: Rechteck 1.5 m x 0.6 m, 2 Runden, nach jeder Bewegung scannen."""
    s_a = int(round(1500.0 / slam.cal.mm_per_step))
    s_b = int(round(600.0 / slam.cal.mm_per_step))
    s_90 = int(round((math.pi / 2.0) * slam.cal.track_width_mm / (2.0 * slam.cal.mm_per_step)))
    for _ in range(2):
        for s in (s_a, s_b):
            step_and_log(link, slam, viz, logf, s, s, args.speed)
            scan_and_log(link, slam, viz, logf, args)
            step_and_log(link, slam, viz, logf, s_90, -s_90, args.speed)  # rechts
            scan_and_log(link, slam, viz, logf, args)


def run_teleop(link, slam, viz, args, logf):
    import termios
    import tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    s_fwd = int(round(100.0 / slam.cal.mm_per_step))                       # 10 cm
    s_turn = int(round(math.radians(15.0) * slam.cal.track_width_mm
                       / (2.0 * slam.cal.mm_per_step)))                    # 15 deg
    # a = links drehen, d = rechts drehen
    try:
        tty.setcbreak(fd)
        print("Teleop: w/s = +/-10 cm, a/d = +/-15 deg, Leertaste = Scan, q = Ende")
        while True:
            ch = sys.stdin.read(1)
            if ch == "q":
                break
            elif ch == "w":
                step_and_log(link, slam, viz, logf, s_fwd, s_fwd, args.speed)
            elif ch == "s":
                step_and_log(link, slam, viz, logf, -s_fwd, -s_fwd, args.speed)
            elif ch == "a":
                step_and_log(link, slam, viz, logf, -s_turn, s_turn, args.speed)
            elif ch == "d":
                step_and_log(link, slam, viz, logf, s_turn, -s_turn, args.speed)
            elif ch == " ":
                scan_and_log(link, slam, viz, logf, args)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def run_replay(path, viz, args):
    """Zeichnet eine mit --log aufgenommene Fahrt offline neu auf."""
    cal = load_calibration(args)
    slam = Slam(cal)
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            e = json.loads(line)
            if e["t"] == "move":
                slam.apply_move(e["l"], e["r"])
            else:
                from sparkimap.scan import Scan
                slam.apply_scan(Scan(e["a"], e["r"]))
            viz.update()
    print(f"Replay fertig: pose = ({slam.pose.x:+.2f}, {slam.pose.y:+.2f}, "
          f"{math.degrees(slam.pose.theta):+.1f} deg), loop_closures={slam.loop_closures}")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/rfcomm0", help="serieller Port (default /dev/rfcomm0)")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--bt", default=None, help="BT-MAC des Sparki, z.B. AA:BB:CC:DD:EE:FF")
    p.add_argument("--sim", action="store_true", help="virtueller Sparki statt Hardware")
    p.add_argument("--teleop", action="store_true", help="per Tastatur steuern")
    p.add_argument("--replay", default=None, help="aufgezeichnete Log-Datei offline abspielen")
    p.add_argument("--headless", action="store_true", help="kein Fenster, nur PNG speichern")
    p.add_argument("--out", default="map.png", help="Ausgabe-PNG im headless-Modus")
    p.add_argument("--log", default=None, help="JSONL-Log der Moves/Scans")
    p.add_argument("--cal", default=None, help="Pfad zu calibration.json")
    p.add_argument("--scan-min", type=int, default=-75, help="Servo-Sweep Anfang (deg, 0=vorne)")
    p.add_argument("--scan-max", type=int, default=75, help="Servo-Sweep Ende (deg)")
    p.add_argument("--scan-step", type=int, default=5)
    p.add_argument("--samples", type=int, default=5, help="Median-Messungen pro Winkel")
    p.add_argument("--speed", type=int, default=35, help="Motor-Speed 0..100 (lieber langsam)")
    args = p.parse_args()

    cal = load_calibration(args)
    slam = Slam(cal)
    viz = MapViz(slam, headless=args.headless or bool(args.replay), out=args.out)

    if args.replay:
        run_replay(args.replay, viz, args)
        viz.update()
        return

    link, robot = connect(args)
    print("ping:", link.ping(), "ms")
    logf = open(args.log, "w", encoding="utf-8") if args.log else open(os.devnull, "w")
    try:
        if args.teleop:
            run_teleop(link, slam, viz, args, logf)
        else:
            run_demo(link, slam, viz, args, logf)
    finally:
        link.stop()
        link.close()
        logf.close()
    viz.update()
    if robot is not None:  # Sim: Ground Truth vergleichen
        from sparkimap.odometry import wrap_angle
        err = math.hypot(slam.pose.x - robot.x, slam.pose.y - robot.y)
        th_err = abs(math.degrees(wrap_angle(slam.pose.theta - robot.th)))
        print(f"Ground Truth: ({robot.x:+.2f}, {robot.y:+.2f}, "
              f"{math.degrees(robot.th):+.1f} deg)")
        print(f"Pose-Fehler: {err * 100:.1f} cm, Winkel-Fehler: {th_err:.2f} deg, "
              f"loop_closures={slam.loop_closures}")
    print(f"pose = ({slam.pose.x:+.2f}, {slam.pose.y:+.2f}, "
          f"{math.degrees(slam.pose.theta):+.1f} deg), out={args.out}")


if __name__ == "__main__":
    main()
