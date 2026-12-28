"""Supervised ArduCopter mission. Default operation is camera-only."""
import argparse
import math
import threading
import time
import cv2
import numpy as np
from pymavlink import mavutil

M = mavutil.mavlink
clock = time.monotonic
GUIDED, LAND = 4, 9  # ArduCopter custom modes
H = np.zeros((60, 48), np.uint8)
H[:, :10] = H[:, -10:] = H[25:35, :] = 255


def sees_h(frame):
    """Match a solid white block H on a dark background in either orientation."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    mask = cv2.threshold(gray, 180, 255, cv2.THRESH_BINARY)[1]
    contours = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[-2]
    for contour in contours:
        if cv2.contourArea(contour) < 500:
            continue
        rect = cv2.minAreaRect(contour)
        w, h = sorted(rect[1])
        if w < 30 or h > 1.8 * w:
            continue
        box = cv2.boxPoints(rect)
        if (box < 1).any() or (box >= [gray.shape[1]-1, gray.shape[0]-1]).any():
            continue
        dst = np.float32([[0, 0], [47, 0], [47, 59], [0, 59]])
        for points in (box, np.roll(box, 1, axis=0)):
            transform = cv2.getPerspectiveTransform(points, dst)
            patch = cv2.warpPerspective(mask, transform, (48, 60),
                                        flags=cv2.INTER_NEAREST)
            if cv2.countNonZero(cv2.bitwise_xor(patch, H)) < H.size * .12:
                return True
    return False


class Camera(threading.Thread):
    def __init__(self, source):
        super().__init__(daemon=True)
        self.source = int(source) if source.isdigit() else source
        self.sample = (0, 0)
        self.failed = False
        self.detected = threading.Event()
        self.stop_event = threading.Event()
        self.start()

    def run(self):
        cap = cv2.VideoCapture(self.source)
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            count = 0
            while not self.stop_event.is_set():
                ok, frame = cap.read()
                if not ok:
                    return
                stamp = clock()
                count = count + 1 if sees_h(frame) else 0
                self.sample = stamp, count
                if count >= 3:
                    self.detected.set()
        finally:
            self.failed = True
            cap.release()

    def check(self):
        stamp, count = self.sample
        if self.failed or clock() - stamp > .6:
            raise RuntimeError("Camera unavailable or stale")
        return count


def velocity(link, north, east):
    link.mav.set_position_target_local_ned_send(
        0, link.target_system, link.target_component, M.MAV_FRAME_LOCAL_NED,
        0xDC7, 0, 0, 0, north, east, 0, 0, 0, 0, 0, 0)


def travel(origin, pos, heading):
    dx, dy = pos.x - origin.x, pos.y - origin.y
    c, s = math.cos(heading), math.sin(heading)
    along, cross = dx*c + dy*s, -dx*s + dy*c
    if abs(cross) > 1.5 or along < -1 or along > 11:
        raise RuntimeError("Outside intended corridor")
    remaining = 10 - along
    if remaining <= .15:
        return None
    forward = min(.75, .65 * remaining)
    right = max(-.3, min(.3, -.5 * cross))
    return forward*c - right*s, forward*s + right*c


def mission(link, cam, altitude):
    hb = link.recv_match(type='HEARTBEAT', blocking=True, timeout=10,
                         condition='HEARTBEAT.autopilot == 3 and HEARTBEAT.type == 13')
    if not hb or hb.get_srcComponent() != 1:
        raise RuntimeError("Expected ArduPilot hexarotor heartbeat")
    sysid = link.target_system = hb.get_srcSystem()
    link.target_component = 1
    def armed():
        return bool(hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
    if armed() or hb.custom_mode != GUIDED:
        raise RuntimeError("Start disarmed in GUIDED")
    def command(cmd, p1=0, p2=0, p7=0):
        link.mav.command_long_send(sysid, 1, cmd, 0, p1, p2, 0, 0, 0, 0, p7)
    for msgid, interval in [(32, 100000), (33, 100000), (245, 500000)]:
        command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, interval)
    data = {}
    last_hb = clock()
    last_send = 0
    def poll():
        nonlocal hb, last_hb, last_send
        if clock() - last_send >= 1:
            link.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            last_send = clock()
        for _ in range(150):
            msg = link.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != sysid or msg.get_srcComponent() != 1:
                continue
            kind = msg.get_type()
            if kind == 'HEARTBEAT':
                hb, last_hb = msg, clock()
            elif kind in ('LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT', 'EXTENDED_SYS_STATE'):
                data[kind] = clock(), msg
            elif kind == 'STATUSTEXT':
                print(msg.text, flush=True)
        if clock() - last_hb > 2.5:
            raise RuntimeError("Heartbeat lost. Pilot intervention required")
    def positions():
        t, local = data['LOCAL_POSITION_NED']
        u, gps = data['GLOBAL_POSITION_INT']
        if clock() - min(t, u) > .8 or not all(map(math.isfinite, (local.x, local.y, local.z))):
            raise RuntimeError("Stale or invalid position")
        return local, gps
    deadline = clock() + 10
    while len(data) < 3 and clock() < deadline:
        poll()
        time.sleep(.03)
    if len(data) < 3:
        raise RuntimeError("Need local/global position and landed state over MAVLink 2")
    def ground():
        t, state = data['EXTENDED_SYS_STATE']
        _, gps = positions()
        if (clock()-t > 2 or state.landed_state != M.MAV_LANDED_STATE_ON_GROUND
                or abs(gps.relative_alt) > 500 or gps.hdg >= 36000
                or hb.custom_mode != GUIDED or cam.check() or cam.detected.is_set()):
            raise RuntimeError("Check ground state, heading, altitude, mode and clear camera")
        return math.radians(gps.hdg / 100)
    ground()
    if armed():
        raise RuntimeError("Armed before ready")
    print("READY. Pilot may arm in GUIDED within 30 seconds. Automatic takeoff follows.", flush=True)
    deadline = clock() + 30
    while not armed():
        poll()
        heading = ground()
        if clock() > deadline:
            raise RuntimeError("Arm window closed")
        time.sleep(.03)

    try:
        command(M.MAV_CMD_NAV_TAKEOFF, p7=altitude)
        deadline = clock() + 25
        origin = None
        next_send = 0
        while True:
            poll()
            if not armed() or hb.custom_mode != GUIDED:
                print("Disarmed or mode changed. Relinquishing control.")
                return
            cam.check()
            if cam.detected.is_set():
                print("H confirmed")
                break
            pos, gps = positions()
            height = gps.relative_alt / 1000.
            if clock() > deadline or height > altitude + 1:
                raise RuntimeError("Phase timeout or altitude exceeded")
            if origin is None:
                if height >= altitude - .2 and abs(pos.vz) < .25:
                    origin, deadline = pos, clock() + 35
                    print("Starting 10 m leg")
            elif clock() >= next_send:
                if abs(height - altitude) > .8:
                    raise RuntimeError("Altitude deviation")
                v = travel(origin, pos, heading)
                if v is None:
                    print("Distance reached")
                    break
                velocity(link, *v)
                next_send = clock() + .1
            time.sleep(.025)
    finally:
        # Respect a mode switch by the pilot or autopilot. Never force disarm.
        deadline = clock() + 4
        while armed() and hb.custom_mode == GUIDED:
            if clock() - last_hb > 2.5 or clock() >= deadline:
                raise RuntimeError("LAND unconfirmed. Pilot take over immediately")
            print("Requesting LAND", flush=True)
            link.mav.set_mode_send(sysid, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, LAND)
            time.sleep(.25)
            poll()
        if armed() and hb.custom_mode == LAND:
            print("LAND confirmed. Monitor descent.", flush=True)
            deadline = clock() + 90
            while armed() and hb.custom_mode == LAND:
                if clock() > deadline:
                    raise RuntimeError("Still armed. Check aircraft")
                time.sleep(.1)
                poll()
            print("Mode changed" if armed() else "Disarmed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', default='0')
    parser.add_argument('--fly', action='store_true')
    parser.add_argument('--link')
    parser.add_argument('--baud', type=int, default=57600)
    parser.add_argument('--altitude', type=float)
    args = parser.parse_args()
    if args.fly and (not args.link or not args.altitude or not 2 <= args.altitude <= 5):
        parser.error("Flight requires --link and --altitude in metres (2 to 5)")
    cam = Camera(args.camera)
    try:
        deadline = clock() + 10
        while not cam.sample[0] and not cam.failed and clock() < deadline:
            time.sleep(.05)
        cam.check()
        if args.fly:
            link = mavutil.mavlink_connection(args.link, baud=args.baud, source_system=254)
            try:
                mission(link, cam, args.altitude)
            finally:
                link.close()
        else:
            while True:
                print("H confirmed" if cam.check() >= 3 else "Searching", flush=True)
                time.sleep(.2)
    finally:
        cam.stop_event.set()
        cam.join(timeout=1)


if __name__ == '__main__':
    main()
