#!/usr/bin/env python3
"""
Two-drone mission with CBF collision avoidance (ArduCopter, GUIDED mode).

Scenarios
  square : each drone flies a square from its own takeoff point (no conflict
           unless you fly both at the same altitude and shrink the offset).
  cross  : head-on swap. Leader flies to the Follower's start point and the
           Follower to the Leader's, at the SAME altitude, so their paths
           collide unless avoidance works. --passes 2 swaps and swaps back.

Avoidance (--avoid)
  none : drones fly straight at their targets (baseline; only the last-resort
         separation guard can stop them).
  cbf  : Control Barrier Function safety filter. The mission computes a
         velocity toward the target; the filter changes it by the smallest
         amount needed so that h = |p_i - p_j|^2 - R^2 never decays faster than
         -alpha*h. A small "pass on the right" swirl breaks head-on deadlock.

Both modes use the same velocity controller (10 Hz GUIDED velocity setpoints),
so the comparison is fair. Horizontal avoidance only; neighbours more than
--z-sep apart vertically are ignored.

Safety layers (always on)
  - SYSID check (Leader=1, Follower=2), pre-arm / GPS / throttle / separation checks
  - Pilot override: either drone leaves GUIDED -> the other goes to LOITER, mission stops
  - Heartbeat or position loss on one drone -> the other goes to LOITER
  - Separation guard (--min-sep, inside the CBF radius) -> both LOITER
  - Ctrl+C / error -> LAND any drone still in GUIDED

Every run writes a CSV log and prints the minimum separation reached.
"""
import argparse
import csv
import math
import time
from pymavlink import mavutil

DEFAULT_PORT1 = "udpin:127.0.0.1:14551"
DEFAULT_PORT2 = "udpin:127.0.0.1:14561"
METERS_PER_DEGREE = 111320.0
PREARM_BIT = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
# SET_POSITION_TARGET type_mask: use velocity only (ignore pos, accel, yaw, yaw rate)
MASK_VEL_ONLY = 0x0DC7
HB_TIMEOUT = 3.0
POS_TIMEOUT = 1.5
REACT_T = 0.8   # s of travel the guard budgets for stopping both drones


# ---------------------------------------------------------------- connection
def connect_fcu(port, baud, expected_sysid, name, rate_hz):
    print(f"[{name}] Connecting on {port}...")
    kwargs = {} if port.startswith(("tcp:", "udp:", "udpin:", "udpout:")) else {"baud": baud}
    conn = mavutil.mavlink_connection(port, **kwargs)
    deadline = time.time() + 30.0
    while time.time() < deadline:
        msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
        if msg is not None and msg.get_srcComponent() == 1:
            sysid = msg.get_srcSystem()
            if expected_sysid is not None and sysid != expected_sysid:
                conn.close()
                raise RuntimeError(f"[{name}] SYSID mismatch: expected {expected_sysid}, got {sysid}")
            conn.target_system = sysid
            conn.target_component = 1
            conn.mav.request_data_stream_send(sysid, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
            # Position/velocity faster than the default stream so avoidance sees fresh data.
            conn.mav.command_long_send(
                sysid, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, int(1e6 / rate_hz), 0, 0, 0, 0, 0,
            )
            print(f"[{name}] Link UP (sysid={sysid})")
            return {
                "name": name, "conn": conn, "sysid": sysid, "last_hb": time.time(), "pos_t": 0.0,
                "mode": mavutil.mode_string_v10(msg),
                "armed": bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
                "fix": None, "lat": None, "lon": None, "alt": None, "vn": 0.0, "ve": 0.0,
                "prearm_ok": False, "rc3": None, "last_statustext": "",
            }
    conn.close()
    raise TimeoutError(f"[{name}] No heartbeat on {port}")


def poll(fcu):
    while True:
        msg = fcu["conn"].recv_match(blocking=False)
        if msg is None:
            break
        if msg.get_srcSystem() != fcu["sysid"] or msg.get_srcComponent() != 1:
            continue
        t = msg.get_type()
        if t == "HEARTBEAT":
            fcu["last_hb"] = time.time()
            fcu["mode"] = mavutil.mode_string_v10(msg)
            fcu["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif t == "GPS_RAW_INT":
            fcu["fix"] = msg.fix_type
        elif t == "GLOBAL_POSITION_INT":
            fcu["lat"] = msg.lat / 1e7
            fcu["lon"] = msg.lon / 1e7
            fcu["alt"] = msg.relative_alt / 1000.0
            fcu["vn"] = msg.vx / 100.0
            fcu["ve"] = msg.vy / 100.0
            fcu["pos_t"] = time.time()
        elif t == "SYS_STATUS":
            present = bool(msg.onboard_control_sensors_present & PREARM_BIT)
            enabled = bool(msg.onboard_control_sensors_enabled & PREARM_BIT)
            healthy = bool(msg.onboard_control_sensors_health & PREARM_BIT)
            fcu["prearm_ok"] = (not present or not enabled) or healthy
        elif t == "RC_CHANNELS":
            fcu["rc3"] = msg.chan3_raw
        elif t == "STATUSTEXT":
            text = msg.text.rstrip("\x00").strip()
            if text:
                fcu["last_statustext"] = text
                print(f"  [{fcu['name']}] FCU: {text}")


# ---------------------------------------------------------------- geometry
def distance_m(lat1, lon1, lat2, lon2):
    dn = (lat2 - lat1) * METERS_PER_DEGREE
    de = (lon2 - lon1) * METERS_PER_DEGREE * math.cos(math.radians(lat1))
    return math.hypot(dn, de)


def to_ne(lat, lon, lat0, lon0):
    """Local North/East metres of (lat, lon) relative to (lat0, lon0)."""
    return ((lat - lat0) * METERS_PER_DEGREE,
            (lon - lon0) * METERS_PER_DEGREE * math.cos(math.radians(lat0)))


# ---------------------------------------------------------------- avoidance
def cbf_filter(p_i, v_des, neighbours, radius, alpha, v_cap):
    """
    Smallest change to v_des (2D, N/E) that satisfies, for every neighbour j,
        d/dt h >= -alpha*h,   h = |p_i - p_j|^2 - radius^2
    i.e.  a . v_i >= a . v_j - alpha*h/2   with a = p_i - p_j.
    One neighbour: exact (projection onto a half-plane). Several: a few passes
    of sequential projection, which is fine for small swarms.
    """
    v = [v_des[0], v_des[1]]
    for _ in range(4):
        changed = False
        for p_j, v_j in neighbours:
            ax, ay = p_i[0] - p_j[0], p_i[1] - p_j[1]
            d2 = ax * ax + ay * ay
            if d2 < 1e-6:
                continue
            h = d2 - radius * radius
            b = ax * v_j[0] + ay * v_j[1] - 0.5 * alpha * h
            lhs = ax * v[0] + ay * v[1]
            if lhs < b:
                k = (b - lhs) / d2
                v[0] += k * ax
                v[1] += k * ay
                changed = True
        if not changed:
            break
    sp = math.hypot(v[0], v[1])
    if sp > v_cap:
        v[0] *= v_cap / sp
        v[1] *= v_cap / sp
    return (v[0], v[1])


def swirl(p_i, v_nom, p_j, v_j, radius, width, gain, speed):
    """
    Pass-on-the-right nudge. When closing on a neighbour inside radius+width,
    add a sideways (clockwise-from-above) velocity relative to the line of sight.
    Both drones do this, so they pass on each other's right and a perfectly
    symmetric head-on meeting cannot deadlock.
    """
    ax, ay = p_i[0] - p_j[0], p_i[1] - p_j[1]
    d = math.hypot(ax, ay)
    if d < 1e-3 or d >= radius + width:
        return v_nom
    if math.hypot(v_nom[0], v_nom[1]) < 0.1:
        return v_nom  # parked: do not wiggle
    closing = -(ax * (v_nom[0] - v_j[0]) + ay * (v_nom[1] - v_j[1])) / d
    if closing <= 0.1:
        return v_nom
    w = min(1.0, (radius + width - d) / width)
    e_n, e_e = -ax / d, -ay / d          # unit vector toward the neighbour (N, E)
    t_n, t_e = -e_e, e_n                 # rotate 90 deg clockwise (N up, E right)
    return (v_nom[0] + w * gain * speed * t_n, v_nom[1] + w * gain * speed * t_e)


def compute_command(p, target, peer_p, peer_v, p_args):
    """Pure function: velocity toward target, optionally filtered. Returns (v_nom, v_cmd)."""
    dn, de = target[0] - p[0], target[1] - p[1]
    dist = math.hypot(dn, de)
    sp = min(p_args.speed, p_args.kp * dist)
    v_nom = (dn / dist * sp, de / dist * sp) if dist > 1e-3 else (0.0, 0.0)
    v_cmd = v_nom
    if p_args.avoid == "cbf" and peer_p is not None:
        v_adj = swirl(p, v_nom, peer_p, peer_v, p_args.radius, p_args.swirl_width,
                      p_args.swirl, p_args.speed)
        v_cap = 1.5 * p_args.speed + 0.5
        v_cmd = cbf_filter(p, v_adj, [(peer_p, peer_v)], p_args.radius, p_args.alpha, v_cap)
    return v_nom, v_cmd


# ---------------------------------------------------------------- prechecks
def wait_ready(leader, follower, require_3d, check_rc, min_ground_sep, timeout=120.0):
    print("[PRECHECK] Waiting for GPS, Pre-Arm OK, and throttle down...")
    t0 = time.time()
    last_log = 0.0
    while time.time() - t0 < timeout:
        poll(leader)
        poll(follower)

        ready = True
        for fcu in (leader, follower):
            gps_ok = (
                fcu["lat"] is not None
                and fcu["lon"] is not None
                and (abs(fcu["lat"]) > 1e-3 or abs(fcu["lon"]) > 1e-3)
                and (not require_3d or (fcu["fix"] is not None and fcu["fix"] >= 3))
            )
            rc_ok = (not check_rc) or (fcu["rc3"] is not None and fcu["rc3"] <= 1150)
            if not (gps_ok and fcu["prearm_ok"] and rc_ok):
                ready = False

        if ready:
            sep = distance_m(leader["lat"], leader["lon"], follower["lat"], follower["lon"])
            print(f"[PRECHECK] READY | sep={sep:.2f}m | L(fix={leader['fix']}, rc3={leader['rc3']}) "
                  f"F(fix={follower['fix']}, rc3={follower['rc3']})")
            if sep < min_ground_sep:
                raise RuntimeError(f"Ground separation {sep:.2f}m < {min_ground_sep}m")
            return

        now = time.time()
        if now - last_log >= 2.0:
            for fcu in (leader, follower):
                extra = f" msg='{fcu['last_statustext']}'" if fcu["last_statustext"] else ""
                print(f"  [{fcu['name']}] fix={fcu['fix']} prearm={fcu['prearm_ok']} rc3={fcu['rc3']}{extra}")
            last_log = now
        time.sleep(0.25)

    raise TimeoutError("Timed out waiting for GPS / Pre-Arm / throttle-down")


# ---------------------------------------------------------------- commands
def set_mode(fcu, mode_name, timeout=15.0):
    mode_id = fcu["conn"].mode_mapping()[mode_name]
    t0 = time.time()
    while fcu["mode"] != mode_name:
        if time.time() - t0 > timeout:
            raise RuntimeError(f"[{fcu['name']}] Failed to enter {mode_name} (mode={fcu['mode']})")
        fcu["conn"].set_mode(mode_id)
        time.sleep(0.3)
        poll(fcu)


def arm_and_takeoff(fcu, alt):
    set_mode(fcu, "GUIDED")
    fcu["conn"].mav.command_long_send(
        fcu["sysid"], 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0
    )
    t0 = time.time()
    while not fcu["armed"]:
        poll(fcu)
        if time.time() - t0 > 15.0:
            raise TimeoutError(f"[{fcu['name']}] Arm timeout ({fcu['last_statustext']})")
        time.sleep(0.2)
    fcu["conn"].mav.command_long_send(
        fcu["sysid"], 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt
    )
    print(f"[{fcu['name']}] Armed & taking off -> {alt:.1f}m")


def send_velocity(fcu, vn, ve, vd):
    """GUIDED velocity setpoint, NED m/s. Must be re-sent faster than ~3 s."""
    fcu["conn"].mav.set_position_target_global_int_send(
        0, fcu["sysid"], 1,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        MASK_VEL_ONLY,
        0, 0, 0,
        vn, ve, vd,
        0, 0, 0, 0, 0,
    )


def emergency_hold(drones, reason):
    """
    Stop the given drones NOW and put them in LOITER, all at the same time.
    1) Zero-velocity setpoints go out first: in GUIDED they take effect immediately.
    2) LOITER commands are then sent to every drone in the same loop, repeatedly,
       instead of one drone after another (a mode change is only confirmed by the
       ~1 Hz heartbeat, so doing them in sequence can cost a second per drone).
    """
    print(f"[SAFETY] {reason} -> stopping {', '.join(d['name'] for d in drones)}")
    for _ in range(4):
        for d in drones:
            if d["armed"] and d["mode"] == "GUIDED":
                send_velocity(d, 0.0, 0.0, 0.0)
        time.sleep(0.03)
    t0 = time.time()
    while time.time() - t0 < 6.0:
        pending = [d for d in drones if d["armed"] and d["mode"] == "GUIDED"]
        if not pending:
            break
        for d in pending:
            d["conn"].set_mode(d["conn"].mode_mapping()["LOITER"])
            send_velocity(d, 0.0, 0.0, 0.0)
        time.sleep(0.15)
        for d in drones:
            poll(d)


def handle_override(leader, follower):
    for fcu, peer in ((leader, follower), (follower, leader)):
        if fcu["mode"] != "GUIDED":
            emergency_hold([peer], f"OVERRIDE: {fcu['name']} in {fcu['mode']}")
            return


def land_if_guided(fcu):
    poll(fcu)
    if not fcu["armed"]:
        return False
    if fcu["mode"] != "GUIDED":
        print(f"[SAFETY] {fcu['name']} in {fcu['mode']} (not GUIDED) - skipping LAND")
        return False
    set_mode(fcu, "LAND", timeout=20.0)
    print(f"[{fcu['name']}] Landing...")
    return True


# ---------------------------------------------------------------- in-flight guard
def too_close(h, v, closing, min_sep, react_t=REACT_T):
    """
    Guard predicate. h/v: horizontal/vertical separation (m); closing: approach
    speed (m/s, >0 when closing). Trips early enough to stop both drones: the
    trip distance grows with how fast they are closing.
    """
    return v < min_sep and h < min_sep + max(0.0, closing) * react_t


def guard(leader, follower, min_air_sep):
    """Return True if it is safe to keep flying the mission (last-resort layer)."""
    poll(leader)
    poll(follower)
    now = time.time()

    for fcu, peer in ((leader, follower), (follower, leader)):
        if now - fcu["last_hb"] > HB_TIMEOUT:
            emergency_hold([peer], f"{fcu['name']} heartbeat lost")
            return False
        if fcu["pos_t"] and now - fcu["pos_t"] > POS_TIMEOUT:
            emergency_hold([peer], f"{fcu['name']} position data stale")
            return False

    if leader["mode"] != "GUIDED" or follower["mode"] != "GUIDED":
        handle_override(leader, follower)
        return False

    if None not in (leader["lat"], follower["lat"], leader["alt"], follower["alt"]):
        h = distance_m(leader["lat"], leader["lon"], follower["lat"], follower["lon"])
        v = abs(leader["alt"] - follower["alt"])
        closing = 0.0
        if h > 1e-3:
            dn = (leader["lat"] - follower["lat"]) * METERS_PER_DEGREE
            de = (leader["lon"] - follower["lon"]) * METERS_PER_DEGREE * math.cos(math.radians(leader["lat"]))
            closing = -(dn * (leader["vn"] - follower["vn"]) + de * (leader["ve"] - follower["ve"])) / h
        if too_close(h, v, closing, min_air_sep):
            emergency_hold([leader, follower],
                           f"Too close (h={h:.2f}m, v={v:.2f}m, closing={closing:.2f}m/s)")
            return False
    return True


def wait_alts(leader, follower, l_alt, f_alt, min_air_sep, timeout=60.0):
    t0 = time.time()
    while True:
        if not guard(leader, follower, min_air_sep):
            return False
        l_ok = leader["alt"] is not None and leader["alt"] >= l_alt * 0.95
        f_ok = follower["alt"] is not None and follower["alt"] >= f_alt * 0.95
        if l_ok and f_ok:
            print(f"[TAKEOFF] Leader {leader['alt']:.2f}m | Follower {follower['alt']:.2f}m")
            return True
        if time.time() - t0 > timeout:
            raise TimeoutError("Takeoff altitude timeout")
        time.sleep(0.25)


# ---------------------------------------------------------------- scenarios
def build_square(homes, side):
    corners = [(side, 0.0), (side, side), (0.0, side), (0.0, 0.0)]
    return {name: [(hn + dn, he + de) for dn, de in corners] for name, (hn, he) in homes.items()}


def build_cross(homes, passes):
    L, F = homes["Leader"], homes["Follower"]
    wps = {"Leader": [], "Follower": []}
    for k in range(passes):
        a, b = (F, L) if k % 2 == 0 else (L, F)
        wps["Leader"].append(a)
        wps["Follower"].append(b)
    return wps


# ---------------------------------------------------------------- control loop
class Logger:
    COLS = ["t", "leg", "L_n", "L_e", "L_alt", "F_n", "F_e", "F_alt", "sep_h", "sep_3d",
            "L_vnom_n", "L_vnom_e", "L_vcmd_n", "L_vcmd_e",
            "F_vnom_n", "F_vnom_e", "F_vcmd_n", "F_vcmd_e", "L_filtered", "F_filtered"]

    def __init__(self, path):
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(self.COLS)
        self.t0 = time.time()
        self.cycles = 0
        self.filtered = 0
        self.min_h = float("inf")      # min horizontal sep while vertically close
        self.min_h_t = 0.0
        self.min_3d = float("inf")

    def row(self, leg, pos, alt, info, z_sep):
        sep_h = math.hypot(pos["Leader"][0] - pos["Follower"][0], pos["Leader"][1] - pos["Follower"][1])
        dz = abs(alt["Leader"] - alt["Follower"])
        sep_3d = math.hypot(sep_h, dz)
        t = time.time() - self.t0
        self.cycles += 1
        self.filtered += int(info["Leader"]["active"] or info["Follower"]["active"])
        self.min_3d = min(self.min_3d, sep_3d)
        if dz <= z_sep and sep_h < self.min_h:
            self.min_h, self.min_h_t = sep_h, t
        L, F = info["Leader"], info["Follower"]
        self.w.writerow([
            f"{t:.2f}", leg,
            f"{pos['Leader'][0]:.2f}", f"{pos['Leader'][1]:.2f}", f"{alt['Leader']:.2f}",
            f"{pos['Follower'][0]:.2f}", f"{pos['Follower'][1]:.2f}", f"{alt['Follower']:.2f}",
            f"{sep_h:.2f}", f"{sep_3d:.2f}",
            f"{L['v_nom'][0]:.2f}", f"{L['v_nom'][1]:.2f}", f"{L['v_cmd'][0]:.2f}", f"{L['v_cmd'][1]:.2f}",
            f"{F['v_nom'][0]:.2f}", f"{F['v_nom'][1]:.2f}", f"{F['v_cmd'][0]:.2f}", f"{F['v_cmd'][1]:.2f}",
            int(L["active"]), int(F["active"]),
        ])

    def summary(self, avoid, radius):
        if self.cycles == 0:
            return
        print("\n========== AVOIDANCE SUMMARY ==========")
        print(f"avoid mode           : {avoid}" + (f" (R={radius:.1f}m)" if avoid == "cbf" else ""))
        print(f"control cycles       : {self.cycles}")
        print(f"cycles filter active : {self.filtered}")
        if self.min_h < float("inf"):
            print(f"min horizontal sep   : {self.min_h:.2f} m at t={self.min_h_t:.1f}s (same altitude band)")
        print(f"min 3D separation    : {self.min_3d:.2f} m")
        print("=======================================")

    def close(self):
        self.f.close()


def control_cycle(leader, follower, targets, alts, origin, args):
    lat0, lon0 = origin
    pos, vel, alt = {}, {}, {}
    for fcu in (leader, follower):
        pos[fcu["name"]] = to_ne(fcu["lat"], fcu["lon"], lat0, lon0)
        vel[fcu["name"]] = (fcu["vn"], fcu["ve"])
        alt[fcu["name"]] = fcu["alt"]

    info = {}
    for fcu, peer in ((leader, follower), (follower, leader)):
        n, pn = fcu["name"], peer["name"]
        same_band = abs(alt[n] - alt[pn]) <= args.z_sep
        v_nom, v_cmd = compute_command(
            pos[n], targets[n],
            pos[pn] if same_band else None, vel[pn], args,
        )
        vz_up = max(-1.0, min(1.0, args.kz * (alts[n] - alt[n])))
        send_velocity(fcu, v_cmd[0], v_cmd[1], -vz_up)
        active = math.hypot(v_cmd[0] - v_nom[0], v_cmd[1] - v_nom[1]) > 0.05
        info[n] = {"v_nom": v_nom, "v_cmd": v_cmd, "active": active,
                   "dist": math.hypot(targets[n][0] - pos[n][0], targets[n][1] - pos[n][1])}
    return pos, alt, info


def fly_waypoints(leader, follower, wps, alts, origin, args, logger):
    n_legs = len(wps["Leader"])
    period = 1.0 / args.rate
    for k in range(n_legs):
        targets = {n: wps[n][k] for n in ("Leader", "Follower")}
        print(f"[WP {k + 1}/{n_legs}] Leader -> N={targets['Leader'][0]:.1f} E={targets['Leader'][1]:.1f} | "
              f"Follower -> N={targets['Follower'][0]:.1f} E={targets['Follower'][1]:.1f}")
        t_leg = time.time()
        t_arr = None
        last_log = 0.0
        next_tick = time.time()
        while True:
            if not guard(leader, follower, args.min_sep):
                return False
            pos, alt, info = control_cycle(leader, follower, targets, alts, origin, args)
            logger.row(k + 1, pos, alt, info, args.z_sep)

            now = time.time()
            if t_arr is None and all(info[n]["dist"] <= args.tol for n in info):
                t_arr = now
                print(f"[WP {k + 1}] Reached | L={info['Leader']['dist']:.2f}m F={info['Follower']['dist']:.2f}m")
            if t_arr is not None and now - t_arr >= args.pause:
                break
            if t_arr is None and now - t_leg > args.leg_timeout:
                raise TimeoutError(f"WP {k + 1} not reached in {args.leg_timeout:.0f}s")
            if now - last_log >= 2.0:
                sep = math.hypot(pos["Leader"][0] - pos["Follower"][0], pos["Leader"][1] - pos["Follower"][1])
                print(f"  -> to WP: L={info['Leader']['dist']:.1f}m F={info['Follower']['dist']:.1f}m | "
                      f"sep={sep:.2f}m | filter L={int(info['Leader']['active'])} F={int(info['Follower']['active'])}")
                last_log = now
            next_tick += period
            time.sleep(max(0.0, next_tick - time.time()))
    return True


# ---------------------------------------------------------------- main
def main():
    parser = argparse.ArgumentParser(description="Two-drone mission with CBF collision avoidance")
    parser.add_argument("--port1", default=DEFAULT_PORT1, help="Leader (SYSID 1)")
    parser.add_argument("--port2", default=DEFAULT_PORT2, help="Follower (SYSID 2)")
    parser.add_argument("--baud", type=int, default=57600)
    parser.add_argument("--scenario", choices=["cross", "square"], default="cross")
    parser.add_argument("--avoid", choices=["none", "cbf"], default="cbf")
    parser.add_argument("--alt", type=float, default=4.0, help="Leader altitude (m)")
    parser.add_argument("--alt-sep", type=float, default=3.0,
                        help="Follower flies this much higher (m). Default 3: drones are physically separated")
    parser.add_argument("--side", type=float, default=5.0, help="Square side (m)")
    parser.add_argument("--passes", type=int, default=2, help="Cross scenario: number of swaps")
    parser.add_argument("--speed", type=float, default=1.0, help="Max horizontal speed (m/s)")
    parser.add_argument("--kp", type=float, default=0.8, help="Approach gain toward target (1/s)")
    parser.add_argument("--kz", type=float, default=0.8, help="Altitude-hold gain (1/s)")
    parser.add_argument("--tol", type=float, default=0.6, help="Waypoint acceptance radius (m)")
    parser.add_argument("--pause", type=float, default=2.0, help="Hold at each waypoint (s)")
    parser.add_argument("--radius", type=float, default=3.0, help="CBF safety radius R (m)")
    parser.add_argument("--alpha", type=float, default=1.0, help="CBF decay rate (1/s); higher = later, harder braking")
    parser.add_argument("--swirl", type=float, default=0.8, help="Pass-on-right sideways gain (0 disables)")
    parser.add_argument("--swirl-width", type=float, default=2.0, help="Swirl ramps in over R..R+width (m)")
    parser.add_argument("--z-sep", type=float, default=2.5, help="Ignore neighbours farther than this vertically (m)")
    parser.add_argument("--min-sep", type=float, default=2.5, help="Last-resort guard: both LOITER below this (m)")
    parser.add_argument("--rate", type=float, default=10.0, help="Control loop / position stream rate (Hz)")
    parser.add_argument("--leg-timeout", type=float, default=90.0)
    parser.add_argument("--log", default=None, help="CSV log path (default: cbf_<scenario>_<avoid>_<time>.csv)")
    parser.add_argument("--allow-same-alt", action="store_true",
                        help="SITL ONLY: let the drones share an altitude (real collision risk)")
    parser.add_argument("--sitl", action="store_true", help="Skip 3D-fix and RC throttle checks")
    parser.add_argument("--yes", action="store_true", help="Skip ENTER confirmation")
    args = parser.parse_args()

    # ---- hard safety rules, checked before anything connects or arms
    layered = abs(args.alt_sep) >= 2.5
    if not layered:
        if not (args.sitl and args.allow_same_alt):
            parser.error("--alt-sep < 2.5 m puts both drones at the same altitude. Refused. "
                         "(Same-altitude runs are simulation-only: --sitl --allow-same-alt.)")
        if args.avoid == "none" and args.scenario == "cross":
            parser.error("Head-on crossing at the same altitude with --avoid none is refused: "
                         "it is a deliberate collision course. Use the layered test instead.")
    if args.avoid == "cbf" and not layered:
        # keep the last-resort guard well inside the CBF radius so it does not fight the filter
        args.min_sep = min(args.min_sep, args.radius - 1.0)
    if layered and args.scenario == "cross":
        # Virtual-conflict test: the drones are 3 m apart vertically (physically safe) but the
        # avoidance treats them as if they shared an altitude, so it is exercised for real.
        args.z_sep = 99.0
    if args.min_sep >= args.radius and args.avoid == "cbf":
        print(f"[WARN] --min-sep ({args.min_sep}) >= --radius ({args.radius}): the guard will fire before the filter can help")
    l_alt, f_alt = args.alt, args.alt + args.alt_sep
    log_path = args.log or f"cbf_{args.scenario}_{args.avoid}_{time.strftime('%H%M%S')}.csv"

    leader = follower = None
    logger = None
    completed = False
    try:
        leader = connect_fcu(args.port1, args.baud, 1, "Leader", args.rate)
        follower = connect_fcu(args.port2, args.baud, 2, "Follower", args.rate)

        wait_ready(leader, follower, require_3d=not args.sitl, check_rc=not args.sitl, min_ground_sep=2.5)
        print(f"[PLAN] scenario={args.scenario} avoid={args.avoid} | Leader {l_alt:.1f}m, Follower {f_alt:.1f}m | "
              f"speed {args.speed:.1f}m/s | log={log_path}")
        if args.scenario == "cross" and layered:
            print(f"[PLAN] LAYERED TEST: drones fly {abs(args.alt_sep):.1f} m apart vertically, so they cannot collide. "
                  "Horizontally they head straight at each other; avoidance is judged on horizontal separation.")
            if args.avoid == "none":
                print("[PLAN] Baseline: expect horizontal separation to fall to ~0 m as they pass over/under each other.")
        elif not layered:
            print("[PLAN] !! SAME ALTITUDE (simulation only): a failed avoidance means a real collision in Gazebo.")
        if not args.yes:
            input("Press ENTER to switch to GUIDED, arm, take off and fly the mission (Ctrl+C to abort)... ")

        # Both into GUIDED first so neither is mistaken for a pilot override.
        set_mode(leader, "GUIDED")
        set_mode(follower, "GUIDED")
        arm_and_takeoff(leader, l_alt)
        arm_and_takeoff(follower, f_alt)
        ok = wait_alts(leader, follower, l_alt, f_alt, args.min_sep)

        if ok:
            # Common frame: North/East metres from the Leader's position after takeoff.
            origin = (leader["lat"], leader["lon"])
            homes = {
                "Leader": (0.0, 0.0),
                "Follower": to_ne(follower["lat"], follower["lon"], *origin),
            }
            wps = build_cross(homes, args.passes) if args.scenario == "cross" else build_square(homes, args.side)
            logger = Logger(log_path)
            ok = fly_waypoints(leader, follower, wps, {"Leader": l_alt, "Follower": f_alt}, origin, args, logger)
            completed = ok
        if ok:
            print("[MISSION] Complete")
        else:
            print("[STOP] Mission stopped early - a drone left GUIDED or a safety layer fired. "
                  "Drones left in LOITER: take over, or type 'mode land' in each MAVProxy console.")

        land_l = land_if_guided(leader)
        land_f = land_if_guided(follower)
        t0 = time.time()
        while (land_l and leader["armed"]) or (land_f and follower["armed"]):
            poll(leader)
            poll(follower)
            if time.time() - t0 > 120.0:
                raise TimeoutError("Landing disarm timeout")
            time.sleep(0.5)
        print("[DONE] Mission finished" if completed else "[DONE] Mission stopped early")

    except KeyboardInterrupt:
        print("\n[ABORT] Interrupted by user")
        for fcu in (leader, follower):
            if fcu is not None:
                try:
                    land_if_guided(fcu)
                except Exception as err:
                    print(f"[SAFETY] {fcu['name']}: {err}")
    except Exception as e:
        print(f"[ERROR] {e}")
        for fcu in (leader, follower):
            if fcu is not None:
                try:
                    land_if_guided(fcu)
                except Exception as err:
                    print(f"[SAFETY] {fcu['name']}: {err}")
        raise
    finally:
        if logger is not None:
            logger.summary(args.avoid, args.radius)
            logger.close()
            print(f"[LOG] {log_path}")
        for fcu in (leader, follower):
            if fcu is not None:
                fcu["conn"].close()
                print(f"[{fcu['name']}] Closed.")


if __name__ == "__main__":
    main()
