#!/usr/bin/env python3
# =============================================================================
# safety_gate.py — the thing that actually stops the car.
#
# Sits between whoever wants to drive and the wheels:
#
#     teleop / follow_route  --/cmd_vel_raw-->  [safety_gate]  --/cmd_vel-->  base
#                                                    ^
#                                            /obstacle_info (Tier 1)
#
# Nothing else may publish /cmd_vel while this runs. The robot has no twist_mux
# (not installed), so the mux IS this node, and two publishers on /cmd_vel would
# race — the base takes whichever arrived last, which can be the one that says
# "go" right after this one said "stop".
#
# Velocity sources publish to /cmd_vel_raw. Existing nodes that hardcode
# /cmd_vel do not need editing — remap them on the command line:
#     python3 ros_teleop_panel.py /cmd_vel:=/cmd_vel_raw --web
#     python3 route/ros_move_follow_route.py /cmd_vel:=/cmd_vel_raw ...
#
# THREE WAYS THIS STOPS THE CAR, all of them fail-closed:
#   1. Obstacle inside the braking envelope -> ramp down, then zero.
#   2. /obstacle_info says UNKNOWN (orientation.w == 0). Tier 1 raises this when
#      it cannot fit the ground plane — occluded, or looking at a wall. "I
#      cannot see" is treated exactly like "there is something there".
#   3. Either input goes stale, or was never received at all. If Tier 1 dies,
#      the car stops; it does not coast on the last good reading.
#
# Forward speed is scaled continuously rather than switched, so a far obstacle
# slows the car instead of waiting to slam on the brakes at the stop line:
#     dist >= SLOW_DISTANCE_M  -> full speed
#     STOP_DISTANCE_M .. SLOW  -> linear ramp
#     dist <= STOP_DISTANCE_M  -> 0
#
# Rotation in place is still allowed while blocked, because it is the only way
# to turn away from the obstacle. Note the camera only covers the central ±30°,
# so a rotation is not itself guarded — keep --allow-turn off for the first
# tests and turn by hand.
#
# REVERSE IS NOT GUARDED. Tier 1 looks forward only. The M10P lidar does see
# behind the car, but nothing in this chain consumes it yet, so a negative
# linear.x passes straight through. Do not reverse unless you can see behind it.
#
# Usage:
#   source /opt/ros/noetic/setup.bash
#   python3 Detect/new_detect/avoid/safety_gate.py
#   python3 Detect/new_detect/avoid/safety_gate.py --dry-run   # publish nowhere
#   python3 Detect/new_detect/avoid/safety_gate.py --out /cmd_vel_test
# =============================================================================
import argparse
import sys
import time

try:
    import rospy
    from geometry_msgs.msg import Pose, Twist
    from std_msgs.msg import String
except ModuleNotFoundError:
    sys.exit("rospy not found — source ROS first:\n  source /opt/ros/noetic/setup.bash")

# Braking envelope, SPEED-DEPENDENT:
#     stop_at = MIN_STOP_M + REACTION_S * requested_speed
#     slow_at = stop_at * SLOW_FACTOR
# Fixed thresholds were the first design and they were wrong. Sized for the
# 0.85 m/s cruise they came out at stop 1.2 m / slow 2.5 m, which is right at
# cruise and absurd at the 0.2 m/s used for indoor testing: indoor obstacles sit
# at 1.4-2.0 m, i.e. permanently in the deepest part of the ramp, so a request
# for 0.2 m/s was being served as 0.03 m/s (measured: "SLOW x0.14: obstacle
# 1.38 m -> 0.03 m/s"). Scaling with speed gives
#     0.2 m/s -> slow from 1.10 m, stop at 0.55 m
#     0.85 m/s -> slow from 2.40 m, stop at 1.20 m   (the old cruise numbers)
# The speed used is the REQUESTED one, never the gate's own output — feeding the
# scaled-down output back in would make the envelope shrink as it slows, and the
# two would chase each other.
MIN_STOP_M = 0.35          # floor: never trust readings near the 0.296 m blind spot
REACTION_S = 1.0           # seconds of travel to reserve on top of the floor
SLOW_FACTOR = 2.0          # ramp starts this many times further out than the stop
# Slowest forward speed this base actually moves at. A guess until measured —
# see --min-move. Too low and the ramp's bottom end commands motion that never
# happens; too high and the car approaches faster than the ramp intends.
MIN_MOVE_MPS = 0.08

# Watchdogs. Tier 1 runs at ~13.8 Hz and teleop at 20 Hz, so these are several
# missed messages, not a hair trigger.
OBSTACLE_TIMEOUT_S = 0.5
COMMAND_TIMEOUT_S = 0.5
PUBLISH_HZ = 20.0
# After the last /cmd_vel_raw, keep sending zero this long, then go quiet.
# A gate that publishes zero at 20 Hz forever owns /cmd_vel even when nothing
# drives through it: with teleop publishing /cmd_vel directly, the base got
# "go" and "stop" interleaved and the car stuttered (field, 2026-12-09).
QUIET_AFTER_S = 1.0


class Gate(object):
    def __init__(self, args):
        self.args = args
        self.cmd = None            # last raw command
        self.cmd_t = 0.0
        self.obs = None            # last /obstacle_info  (Aurora, has height)
        self.obs_t = 0.0
        self.lid = None            # last /lidar_obstacle (360 deg, no height)
        self.lid_t = 0.0
        self.last_reason = ""
        self.stopped_since = None

        self.pub = None if args.dry_run else rospy.Publisher(
            args.out, Twist, queue_size=1)
        self.pub_status = rospy.Publisher("/safety_gate_status", String,
                                          queue_size=1)
        rospy.Subscriber(args.src, Twist, self.on_cmd, queue_size=1)
        rospy.Subscriber("/obstacle_info", Pose, self.on_obs, queue_size=1)
        rospy.Subscriber("/lidar_obstacle", Pose, self.on_lidar, queue_size=1)

    def on_cmd(self, msg):
        self.cmd = msg
        self.cmd_t = time.time()

    def on_obs(self, msg):
        self.obs = msg
        self.obs_t = time.time()

    def on_lidar(self, msg):
        self.lid = msg
        self.lid_t = time.time()

    def lidar_distance(self):
        """Nearest forward corridor obstacle per the lidar, or None.

        The lidar may only ever make the decision MORE conservative. It cannot
        authorise motion, because it is one 0.36 m slice and is blind to
        anything below that — measured on this robot, a 0.33 m box 0.51 m dead
        ahead was invisible to it while the Aurora saw it clearly. So "the lidar
        reports nothing" is never treated as clearance, and a stale lidar
        degrades side awareness without releasing the forward brake, which the
        Aurora owns.
        """
        if self.lid is None or time.time() - self.lid_t > OBSTACLE_TIMEOUT_S:
            return None
        if self.lid.orientation.w < 0.5 or self.lid.orientation.x < 0.5:
            return None
        return self.lid.position.x

    @staticmethod
    def _with(twist, v):
        twist.linear.x = v
        return twist

    def decide(self):
        """Returns (Twist to publish, reason string)."""
        out = Twist()
        now = time.time()

        if self.obs is None:
            return out, "STOP: no /obstacle_info yet (is tier1_geometry.py running?)"
        if now - self.obs_t > OBSTACLE_TIMEOUT_S:
            return out, "STOP: /obstacle_info stale %.1fs" % (now - self.obs_t)
        if self.cmd is None:
            return out, "idle: no command on %s" % self.args.src
        if now - self.cmd_t > COMMAND_TIMEOUT_S:
            return out, "STOP: command stale %.1fs (driver died?)" % (now - self.cmd_t)

        if self.obs.orientation.w < 0.5:
            # Blind forward = no forward motion. But turning and backing away
            # are exactly how the camera gets its view back: with a person
            # standing close (or the car parallel beside them) the body fills
            # the frame, Tier 1 cannot fit the ground, and the old "zero
            # everything" froze the car for minutes (field, 2026-12-09:
            # 30-50 % UNKNOWN frames, robot never moved again). Rotation and
            # reverse are not watched by the forward sensor in any state; the
            # driver checks the body sweep against the 360 deg lidar.
            if self.args.unknown_freeze or not self.args.allow_turn:
                return out, "STOP: Tier-1 UNKNOWN (cannot see the ground)"
            out.angular.z = self.cmd.angular.z
            out.linear.x = min(self.cmd.linear.x, 0.0)
            return out, ("Tier-1 UNKNOWN: forward blocked, turn %+.2f / reverse %.2f passed"
                         % (out.angular.z, out.linear.x))

        dist = self.obs.position.x
        source = "aurora"
        ld = self.lidar_distance()
        if ld is not None and ld < dist:
            dist, source = ld, "lidar"
        want_v = self.cmd.linear.x
        out.angular.z = self.cmd.angular.z

        # Reverse and rotation are not constrained by a forward-looking sensor.
        if want_v <= 0.0:
            out.linear.x = want_v
            return out, ("reverse %.2f m/s — UNGUARDED, nothing watches behind"
                         % want_v) if want_v < 0 else "held (v=0)"

        stop_at = self.args.min_stop + self.args.reaction * want_v
        slow_at = stop_at * self.args.slow_factor

        if dist <= stop_at:
            out.linear.x = 0.0
            if not self.args.allow_turn:
                out.angular.z = 0.0
            return out, ("STOP: obstacle %.2f m <= %.2f m [%s] (h %.2f m, lat %+.2f m)%s"
                         % (dist, stop_at, source, self.obs.position.z,
                            self.obs.position.y,
                            "" if self.args.allow_turn else ", turning blocked"))

        if dist < slow_at:
            scale = (dist - stop_at) / (slow_at - stop_at)
            v = want_v * scale
            # A differential base has static friction: below some speed the
            # wheels simply do not turn, and a non-zero command that produces no
            # motion is indistinguishable from a hung system. Measured: a
            # request for 0.20 m/s with the obstacle at 0.79 m came out as
            # 0.088 m/s and the car did not visibly move, which read as "the
            # remote is laggy". So creep at the floor instead of below it — the
            # stop line still ends the approach, this only decides whether the
            # approach is visible.
            if 0.0 < v < self.args.min_move:
                v = self.args.min_move
                return (self._with(out, v),
                        "CREEP %.2f m/s (ramp wanted %.3f, below --min-move): "
                        "obstacle %.2f m, stopping at %.2f m"
                        % (v, want_v * scale, dist, stop_at))
            out.linear.x = v
            return out, ("SLOW x%.2f: obstacle %.2f m [%s] (ramp %.2f-%.2f m) -> %.2f m/s"
                         % (scale, dist, source, stop_at, slow_at, out.linear.x))

        out.linear.x = want_v
        return out, ("clear (%.2f m ahead [%s], ramp starts %.2f m) %.2f m/s"
                     % (dist, source, slow_at, out.linear.x))

    def spin(self):
        rate = rospy.Rate(PUBLISH_HZ)
        last_log = 0.0
        while not rospy.is_shutdown():
            twist, reason = self.decide()
            quiet = (self.cmd is None
                     or time.time() - self.cmd_t > COMMAND_TIMEOUT_S + QUIET_AFTER_S)
            if self.pub is not None and not quiet:
                self.pub.publish(twist)
            if quiet:
                reason = "quiet (no driver on %s): not publishing /cmd_vel" % self.args.src
            self.pub_status.publish(String(reason))
            # De-duplicate on the CATEGORY, not the whole string: every reason
            # carries live numbers, so comparing full strings made "STOP:
            # command stale 42.2s" differ from "...42.3s" and the log filled at
            # 20 Hz. Still re-print every 2 s so a standing condition's numbers
            # stay visible.
            cat = reason.split(":")[0].split(" x")[0]
            now = time.time()
            if cat != self.last_reason or now - last_log > 2.0:
                (rospy.logwarn if reason.startswith("STOP")
                 else rospy.loginfo)(reason)
                self.last_reason = cat
                last_log = now
            rate.sleep()
        # One explicit zero on the way out; relying on the base's own timeout
        # to notice we stopped publishing would leave it rolling meanwhile.
        if self.pub is not None:
            self.pub.publish(Twist())


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", default="/cmd_vel_raw", help="velocity input (default %(default)s)")
    ap.add_argument("--out", default="/cmd_vel", help="velocity output (default %(default)s)")
    ap.add_argument("--dry-run", action="store_true",
                    help="decide and report, but publish no velocity at all")
    ap.add_argument("--allow-turn", action="store_true",
                    help="allow rotation in place while blocked (NOT guarded: the "
                         "camera only covers the central ±30°)")
    ap.add_argument("--min-stop", type=float, default=MIN_STOP_M,
                    help="stop-distance floor in m (default %(default)s)")
    ap.add_argument("--reaction", type=float, default=REACTION_S,
                    help="seconds of travel added per m/s requested "
                         "(default %(default)s)")
    ap.add_argument("--slow-factor", type=float, default=SLOW_FACTOR,
                    help="ramp starts this x the stop distance (default %(default)s)")
    ap.add_argument("--unknown-freeze", action="store_true",
                    help="on Tier-1 UNKNOWN stop turning and reversing too (old "
                         "behaviour). Default: block forward only.")
    ap.add_argument("--min-move", type=float, default=MIN_MOVE_MPS,
                    help="slowest speed the base actually moves at, m/s (default "
                         "%(default)s). Inside the ramp the gate creeps at this "
                         "rather than commanding something the wheels ignore. "
                         "MEASURE IT on your base and set it; 0 disables")
    args, _ = ap.parse_known_args()

    rospy.init_node("safety_gate")
    if args.dry_run:
        rospy.logwarn("DRY RUN — nothing is published to %s", args.out)
    rospy.loginfo("%s -> %s   stop = %.2f + %.2f*v m, slow = stop*%.1f   "
                  "turn-while-blocked=%s", args.src, args.out, args.min_stop,
                  args.reaction, args.slow_factor, args.allow_turn)
    rospy.loginfo("    creep floor %.3f m/s (--min-move)", args.min_move)
    for v in (0.2, 0.5, 0.85):
        s = args.min_stop + args.reaction * v
        rospy.loginfo("    at %.2f m/s: slow from %.2f m, stop at %.2f m",
                      v, s * args.slow_factor, s)
    Gate(args).spin()


if __name__ == "__main__":
    main()
