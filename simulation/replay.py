"""Replay the animated USD through the installed ROS 2 shelf mapper in isolation."""
import argparse
import csv
import os
import time

os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "OFF"
os.environ["ROS_DOMAIN_ID"] = "91"

import rclpy
from light_curtain.msg import BeamStatus, CurtainStatus, PickStatus, ShelfHands
from light_curtain_nodes.shelf_mapper import ShelfMapperNode
from pxr import Usd
from rack import FPS, OUT, PER_REACH, ROOT, SCENE, TARGETS, sample_stage
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


def status(bits, stamp):
    msg = CurtainStatus(beam_count=len(bits), blocked_count=sum(bits), any_blocked=any(bits))
    msg.header.stamp = stamp
    msg.header.frame_id = "simulated"
    msg.beams = [BeamStatus(index=i, blocked=b, health=BeamStatus.HEALTH_OK)
                 for i, b in enumerate(bits)]
    return msg


def run(executor, sim, mapper, human=False):
    def wait_for(predicate, reason):
        end = time.monotonic() + 3
        while not predicate():
            if time.monotonic() >= end:
                raise TimeoutError(reason)
            executor.spin_once(timeout_sec=.05)

    clock = sim.create_publisher(Clock, "/clock", 10)
    glr = sim.create_publisher(CurtainStatus, "/gl_r/status", 10)
    glv = sim.create_publisher(CurtainStatus, "/gl_v/status", 10)
    plan = sim.create_publisher(String, "/shelf/pick_list", 10)
    hands, picks = [], []
    sim.create_subscription(ShelfHands, "/shelf/hands", hands.append, 10)
    sim.create_subscription(PickStatus, "/shelf/pick_status", picks.append, 10)
    wait_for(lambda: all(p.get_subscription_count() for p in (clock, glr, glv, plan))
             and mapper.pub.get_subscription_count() and mapper.pick_pub.get_subscription_count(),
             "waiting for ROS 2 topic discovery")

    def publish(frame, x, y):
        # ROS uses zero as the uninitialised time. Advance before both samples.
        now = rclpy.time.Time(nanoseconds=round((frame + 1) * 1e9 / FPS))
        clock.publish(Clock(clock=now.to_msg()))
        wait_for(lambda: mapper.get_clock().now().nanoseconds == now.nanoseconds, "clock")
        # Use a fixed callback order and reject messages queued for an earlier tick.
        stamp = now.to_msg()
        for axis, publisher, bits in (("X", glr, x), ("Y", glv, y)):
            hands.clear()
            publisher.publish(status(bits, stamp))
            wait_for(lambda: hands and hands[-1].header.stamp == stamp,
                     f"frame {frame} mapper response for {axis}")
        return hands[-1]

    expected = ["R1C2", "R2C3"] if human else [f"R{r}C{c}" for r, c in TARGETS if c <= 4]
    plan.publish(String(data=",".join(expected)))
    wait_for(lambda: picks and picks[-1].expected == expected, "loading pick list")
    if human:
        return check_operator(publish, picks)
    stage = Usd.Stage.Open(str(SCENE))
    OUT.mkdir(parents=True, exist_ok=True)
    verified = []
    visits = set()
    with (OUT / "replay.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["frame", "target", "palm_x_m", "palm_y_m", "palm_z_m",
                         "gl_r_bits", "gl_v_bits", "valid", "confirmed", "pick_state"])
        for frame, palm, x, y in sample_stage(stage):
            index, step = divmod(frame, PER_REACH)
            row, col = TARGETS[index]
            target = f"R{row}C{col}"
            msg = publish(frame, x, y)
            confirmed = [f"R{cell.row}C{cell.col}" for cell in msg.hands]
            writer.writerow([frame, target, *palm, "".join(map(str, map(int, x))),
                             "".join(map(str, map(int, y))), msg.valid,
                             " ".join(confirmed), picks[-1].state])
            if any(cell != target or col == 5 for cell in confirmed):
                raise AssertionError(f"Frame {frame}: {target} gave {confirmed}")
            if step == 24:
                wanted = [target] if col <= 4 else []
                if not msg.valid or not any(x) or any(y) != (col <= 4) or confirmed != wanted:
                    raise AssertionError(f"{target}: {confirmed}, {msg.detail}")
                if target in picks[-1].done:
                    raise AssertionError(f"Premature credit for {target}")
            if step == PER_REACH - 1:
                if any(x) or any(y) or confirmed or not msg.valid:
                    raise AssertionError(f"Missing withdrawal for {target}")
                if col <= 4:
                    verified.append(target)
                if sorted(picks[-1].done) != sorted(verified):
                    raise AssertionError(f"{target}: {picks[-1].done}, {picks[-1].detail}")
                last = picks[-1].visits[-1]
                if not last.final or last.visit_id in visits:
                    raise AssertionError(f"Missing final visit for {target}")
                visits.add(last.visit_id)
                if col <= 4:
                    if last.verdict != "OK" or last.options != [target]:
                        raise AssertionError(f"{target}: {last}")
                    if len(verified) == len(expected) and picks[-1].state != "OK":
                        raise AssertionError(picks[-1].detail)
                elif (last.verdict != "ERROR" or last.options or picks[-1].state != "ERROR"
                      or last.note != "reach ended without a confirmed cell"):
                    raise AssertionError(f"Expected an unconfirmed reach for {target}: {last}")
                print(target, last.verdict, last.note)
    print(f"PASS: {len(verified)} monitored (set OK), {len(visits) - len(verified)} expected errors")


def check_operator(publish, picks):
    from human import CYCLE, HUMAN, TRIALS
    from human_truth import samples

    stage = Usd.Stage.Open(str(HUMAN))
    output = OUT / "human" / "mapper.csv"
    output.parent.mkdir(parents=True, exist_ok=True)
    approved = set()
    with output.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["frame", "trial", "hands_breaking_beams", "multiple_hands",
                         "confirmed", "pick_state", "credited"])
        for row in samples(stage):
            # The mapper receives the two raw unions only, never side identity or targets.
            x = [v == "1" for v in row["gl_r_bits"]]
            y = [v == "1" for v in row["gl_v_bits"]]
            msg = publish(row["frame"], x, y)
            cells = [f"R{c.row}C{c.col}" for c in msg.hands]
            done = set(picks[-1].done)
            writer.writerow([row["frame"], row["trial"], row["hands_breaking_beams"],
                             msg.multiple_hands, " ".join(cells), picks[-1].state,
                             " ".join(sorted(done))])
            targets = [row[k] for k in ("left_target", "right_target") if row[k]]
            single = len(targets) == 1
            if row["step"] == 43:
                expected = targets if single else []
                if (not msg.valid or cells != expected or msg.multiple_hands == single
                        or done != approved):
                    raise AssertionError((row["trial"], cells, msg.detail, done))
                print(row["trial"], cells if single else "multiple hands flagged")
            if row["step"] == CYCLE-1:
                if single:
                    approved.update(targets)
                if (any(x) or any(y) or not msg.valid or msg.multiple_hands or cells
                        or done != approved or len(picks[-1].visits) != row["frame"] // CYCLE + 1
                        or picks[-1].visits[-1].verdict != ("OK" if single else "ERROR")):
                    raise AssertionError((row["trial"], msg.detail, picks[-1].detail))
    print(f"PASS: {len(TRIALS)} trials, {len(approved)} single-hand credits. See {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--human", action="store_true", help="Check the operator in one-hand mode")
    args = parser.parse_args()
    config = ROOT / "main_workspace/src/light_curtain/config/shelf_mapper.yaml"
    rclpy.init(args=["--ros-args", "--params-file", str(config), "-p", "use_sim_time:=true"])
    executor = SingleThreadedExecutor()
    sim = Node("rack_simulation")
    mapper = ShelfMapperNode()
    executor.add_node(sim)
    executor.add_node(mapper)
    try:
        run(executor, sim, mapper, args.human)
    finally:
        executor.shutdown()
        sim.destroy_node()
        mapper.destroy_node()
        rclpy.shutdown()
