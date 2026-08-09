import base64
import math
import socket
import struct
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus


UBX_SYNC1 = 0xB5
UBX_SYNC2 = 0x62
UBX_CLASS_CFG = 0x06
UBX_ID_CFG_MSG = 0x01
UBX_CLASS_NAV = 0x01
UBX_ID_PVT = 0x07
UBX_ID_STATUS = 0x03
UBX_CLASS_NMEA = 0xF0
UBX_ID_GGA = 0x00

# UBX-NAV-PVT payload offsets.
PVT_ITOW = 0
PVT_YEAR = 4
PVT_MONTH = 6
PVT_DAY = 7
PVT_HOUR = 8
PVT_MIN = 9
PVT_SEC = 10
PVT_VALID = 11
PVT_FIXTYPE = 20
PVT_FLAGS = 21
PVT_NUMSV = 23
PVT_LON = 24
PVT_LAT = 28
PVT_HMSL = 36
PVT_HACC = 40
PVT_VACC = 44
PVT_GSPEED = 60
PVT_HEADMOT = 64

# UBX-NAV-STATUS payload offsets.
STA_ITOW = 0
STA_GPSFIX = 4
STA_FLAGS = 5
STA_FIXSTAT = 6
STA_TTFF = 8
STA_MSSS = 12


def _ubx_checksum(data: bytes) -> bytes:
    ck_a = 0
    ck_b = 0
    for byte in data:
        ck_a = (ck_a + byte) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return bytes([ck_a, ck_b])


def _build_ubx(message_class: int, message_id: int, payload: bytes) -> bytes:
    length = len(payload)
    header = bytes(
        [
            UBX_SYNC1,
            UBX_SYNC2,
            message_class,
            message_id,
            length & 0xFF,
            (length >> 8) & 0xFF,
        ]
    )
    return header + payload + _ubx_checksum(header[2:] + payload)


def _nav_status(gnss_fix_ok: int, diff_soln: int, carr_soln: int) -> int:
    if not gnss_fix_ok:
        return NavSatStatus.STATUS_NO_FIX
    if carr_soln == 2:
        return NavSatStatus.STATUS_GBAS_FIX
    if carr_soln == 1:
        return NavSatStatus.STATUS_SBAS_FIX
    if diff_soln:
        return NavSatStatus.STATUS_SBAS_FIX
    return NavSatStatus.STATUS_FIX


def _fix_type_string(fix_type: int) -> str:
    values = {
        0: "No fix",
        1: "Dead reckoning",
        2: "2D-fix",
        3: "3D-fix",
        4: "GNSS+DR",
        5: "Time only",
    }
    return values.get(fix_type, f"Unknown({fix_type})")


def _rtk_state(gnss_fix_ok: int, diff_soln: int, carr_soln: int) -> str:
    if carr_soln == 2:
        return "RTK Fixed"
    if carr_soln == 1:
        return "RTK Float"
    if diff_soln:
        return "DGNSS"
    if gnss_fix_ok:
        return "3D Fix"
    return "No Fix"


class StreamParser:
    """Extract UBX NAV-PVT/NAV-STATUS and NMEA GGA from a mixed stream."""

    MAX_BUF = 16384

    def __init__(self, pvt_callback, status_callback, gga_callback):
        self._ubx_buf = bytearray()
        self._mixed_buf = bytearray()
        self._pvt_callback = pvt_callback
        self._status_callback = status_callback
        self._gga_callback = gga_callback

    def feed(self, data: bytes) -> None:
        self._ubx_buf.extend(data)
        self._mixed_buf.extend(data)
        if len(self._ubx_buf) > self.MAX_BUF:
            self._ubx_buf = self._ubx_buf[-self.MAX_BUF :]
        if len(self._mixed_buf) > self.MAX_BUF:
            self._mixed_buf = self._mixed_buf[-self.MAX_BUF :]

    def parse(self) -> None:
        self._parse_ubx()
        self._parse_nmea()

    def _parse_ubx(self) -> None:
        buf = self._ubx_buf
        while len(buf) >= 2:
            idx = -1
            for i in range(len(buf) - 1):
                if buf[i] == UBX_SYNC1 and buf[i + 1] == UBX_SYNC2:
                    idx = i
                    break

            if idx == -1:
                self._ubx_buf = bytearray(buf[-1:])
                return
            if idx > 0:
                del buf[:idx]
            if len(buf) < 8:
                return

            payload_len = struct.unpack_from("<H", buf, 4)[0]
            total_len = 6 + payload_len + 2
            if len(buf) < total_len:
                return

            packet_body = bytes(buf[2 : 6 + payload_len])
            payload = bytes(buf[6 : 6 + payload_len])
            ck_recv = bytes(buf[6 + payload_len : total_len])

            if _ubx_checksum(packet_body) == ck_recv:
                message_class = packet_body[0]
                message_id = packet_body[1]
                if message_class == UBX_CLASS_NAV and message_id == UBX_ID_PVT:
                    self._pvt_callback(payload)
                elif message_class == UBX_CLASS_NAV and message_id == UBX_ID_STATUS:
                    self._status_callback(payload)

            del buf[:total_len]

    def _parse_nmea(self) -> None:
        buf = self._mixed_buf
        while buf:
            sync_idx = self._find_ubx_sync(buf)
            dollar_idx = buf.find(b"$")

            if sync_idx == -1 and dollar_idx == -1:
                self._mixed_buf = bytearray(buf[-1:])
                return

            if sync_idx != -1 and (dollar_idx == -1 or sync_idx < dollar_idx):
                if sync_idx > 0:
                    del buf[:sync_idx]
                if len(buf) < 6:
                    return
                payload_len = struct.unpack_from("<H", buf, 4)[0]
                total_len = 6 + payload_len + 2
                if len(buf) < total_len:
                    return
                del buf[:total_len]
                continue

            if dollar_idx > 0:
                del buf[:dollar_idx]

            newline_idx = buf.find(b"\n")
            if newline_idx == -1:
                if len(buf) > 256:
                    del buf[:-256]
                return

            line = bytes(buf[:newline_idx]).replace(b"\r", b"")
            del buf[: newline_idx + 1]
            try:
                sentence = line.decode("ascii", errors="ignore").strip()
            except UnicodeDecodeError:
                continue
            if sentence.startswith("$GNGGA") or sentence.startswith("$GPGGA"):
                self._gga_callback(sentence)

    @staticmethod
    def _find_ubx_sync(buf: bytearray) -> int:
        for i in range(len(buf) - 1):
            if buf[i] == UBX_SYNC1 and buf[i + 1] == UBX_SYNC2:
                return i
        return -1


class GpsNode(Node):
    def __init__(self):
        super().__init__("gps_node")

        self.declare_parameter("port", "/dev/ttyGPS")
        self.declare_parameter("baudrate", 38400)
        self.declare_parameter("frame_id", "gps_link")
        self.declare_parameter("fix_topic", "/gps/fix")
        self.declare_parameter("vel_topic", "/gps/vel")
        self.declare_parameter("heading_topic", "/gps/heading")
        self.declare_parameter("heading_min_speed_mps", 0.3)
        self.declare_parameter("heading_yaw_variance", 0.05)
        self.declare_parameter("ntrip_host", "RTS2.ngii.go.kr")
        self.declare_parameter("ntrip_port", 2101)
        self.declare_parameter("ntrip_user", "tars260223")
        self.declare_parameter("ntrip_pass", "ngii")
        self.declare_parameter("mountpoint", "VRS-RTCM32")
        self.declare_parameter("reconnect_delay", 5.0)
        self.declare_parameter("gga_interval", 1.0)
        self.declare_parameter("diag_log_interval", 10.0)
        self.declare_parameter("enable_nmea_gga", True)

        self._port = self.get_parameter("port").value
        self._baud = int(self.get_parameter("baudrate").value)
        self._frame = self.get_parameter("frame_id").value
        self._fix_topic = self.get_parameter("fix_topic").value
        self._vel_topic = self.get_parameter("vel_topic").value
        self._heading_topic = self.get_parameter("heading_topic").value
        self._heading_min_speed = float(self.get_parameter("heading_min_speed_mps").value)
        self._heading_yaw_variance = float(self.get_parameter("heading_yaw_variance").value)
        self._nhost = self.get_parameter("ntrip_host").value
        self._nport = int(self.get_parameter("ntrip_port").value)
        self._nuser = self.get_parameter("ntrip_user").value
        self._npass = self.get_parameter("ntrip_pass").value
        self._mount = self.get_parameter("mountpoint").value
        self._rdelay = float(self.get_parameter("reconnect_delay").value)
        self._gga_interval = float(self.get_parameter("gga_interval").value)
        self._diag_log_interval = float(self.get_parameter("diag_log_interval").value)
        self._enable_nmea_gga = bool(self.get_parameter("enable_nmea_gga").value)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._pub_fix = self.create_publisher(NavSatFix, self._fix_topic, qos)
        self._pub_vel = self.create_publisher(TwistStamped, self._vel_topic, qos)
        self._pub_heading = self.create_publisher(
            PoseWithCovarianceStamped, self._heading_topic, qos
        )
        # Foxglove-only visualization topic. This is intentionally separate
        # from /gps/heading so a held/stale heading is never fed back to EKF.
        self._pub_heading_visual = self.create_publisher(
            PoseWithCovarianceStamped, '/gps/heading_visual', qos
        )
        self._odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._visual_odom_callback, 10
        )
        self._visual_timer = self.create_timer(
            0.2, self._publish_visual_heading
        )

        self._ser = None
        self._stop = threading.Event()
        self._serial_lock = threading.Lock()
        self._state_lock = threading.Lock()

        self._last_gga_raw = ""
        self._last_gga_quality = None
        self._last_gga_numsv = ""
        self._last_gga_hdop = ""
        self._last_status = {}
        self._last_pvt = {}
        self._last_diag_log = 0.0
        self._ntrip_status = "idle"
        self._ntrip_bytes = 0
        self._ntrip_gga_count = 0
        self._visual_x = 0.0
        self._visual_y = 0.0
        self._visual_yaw = 0.0
        self._last_gps_heading_yaw = None

        try:
            self._ser = serial.Serial(self._port, self._baud, timeout=0.2)
            self.get_logger().info(f"GPS port connected: {self._port}")
        except serial.SerialException as exc:
            self.get_logger().error(f"GPS port connection failed: {exc}")
            raise RuntimeError("GPS connection failed") from exc

        self._t_reader = threading.Thread(target=self._reader_thread, daemon=True)
        self._t_ntrip = threading.Thread(target=self._ntrip_thread, daemon=True)
        self._t_reader.start()
        self._t_ntrip.start()

        self.get_logger().info(
            f"GPS node started: NTRIP {self._nhost}:{self._nport}/{self._mount}, "
            f"fix_topic={self._fix_topic}"
        )

    def _ntrip_request(self) -> bytes:
        credentials = base64.b64encode(
            f"{self._nuser}:{self._npass}".encode("utf-8")
        ).decode("ascii")
        mountpoint = self._mount if self._mount.startswith("/") else f"/{self._mount}"
        request = (
            f"GET {mountpoint} HTTP/1.0\r\n"
            f"Host: {self._nhost}\r\n"
            "User-Agent: NTRIP ROS2Client/1.0\r\n"
            f"Authorization: Basic {credentials}\r\n"
            "Ntrip-Version: Ntrip/1.0\r\n"
            "Connection: close\r\n\r\n"
        )
        return request.encode("ascii")

    def _ntrip_thread(self) -> None:
        request = self._ntrip_request()
        while not self._stop.is_set():
            sock = None
            try:
                self._set_ntrip_status(f"connecting {self._nhost}")
                sock = socket.create_connection((self._nhost, self._nport), timeout=10)
                sock.sendall(request)

                header = b""
                while not self._stop.is_set():
                    chunk = sock.recv(1)
                    if not chunk:
                        break
                    header += chunk
                    if b"\r\n\r\n" in header:
                        break
                    if len(header) > 512:
                        break

                lines = header.decode("utf-8", errors="ignore").splitlines()
                first = lines[0] if lines else ""
                if "200" not in first and "ICY" not in first:
                    self._set_ntrip_status(f"auth failed: {first}")
                    self.get_logger().error(f"[NTRIP] authentication failed: {first}")
                    self._stop.wait(timeout=self._rdelay)
                    continue

                self._set_ntrip_status(f"connected {self._mount}")
                self.get_logger().info(f"[NTRIP] connected: {first.strip()}")
                sock.settimeout(0.2)
                last_gga_sent = 0.0

                while not self._stop.is_set():
                    try:
                        rtcm = sock.recv(4096)
                        if rtcm:
                            with self._serial_lock:
                                self._ser.write(rtcm)
                            with self._state_lock:
                                self._ntrip_bytes += len(rtcm)
                        elif rtcm == b"":
                            self._set_ntrip_status("server closed; reconnecting")
                            break
                    except socket.timeout:
                        pass

                    now = time.monotonic()
                    if now - last_gga_sent >= self._gga_interval:
                        gga = self._get_gga_raw()
                        if gga:
                            try:
                                sock.sendall(gga.encode("ascii"))
                                last_gga_sent = now
                                with self._state_lock:
                                    self._ntrip_gga_count += 1
                            except OSError:
                                break

                    self._update_ntrip_stream_status()

            except (socket.timeout, ConnectionRefusedError, OSError) as exc:
                if not self._stop.is_set():
                    self._set_ntrip_status(f"connection error: {exc}")
                    self.get_logger().warn(
                        f"[NTRIP] connection error: {exc}; reconnecting in {self._rdelay}s"
                    )
                    self._stop.wait(timeout=self._rdelay)
            except Exception as exc:
                if not self._stop.is_set():
                    self._set_ntrip_status(f"{type(exc).__name__}: {exc}")
                    self.get_logger().error(f"[NTRIP] error: {exc}")
                    self._stop.wait(timeout=self._rdelay)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass

    def _reader_thread(self) -> None:
        self._enable_messages()
        parser = StreamParser(
            pvt_callback=self._on_nav_pvt,
            status_callback=self._on_nav_status,
            gga_callback=self._on_gga,
        )

        while not self._stop.is_set():
            try:
                nbytes = self._ser.in_waiting or 1
                with self._serial_lock:
                    data = self._ser.read(nbytes)
                if not data:
                    continue
                parser.feed(data)
                parser.parse()
            except serial.SerialException as exc:
                if not self._stop.is_set():
                    self.get_logger().error(f"[Reader] serial error: {exc}")
                break
            except Exception as exc:
                if not self._stop.is_set():
                    self.get_logger().warn(f"[Reader] error: {exc}")

    def _enable_messages(self) -> None:
        self._enable_msg(UBX_CLASS_NAV, UBX_ID_PVT)
        self._enable_msg(UBX_CLASS_NAV, UBX_ID_STATUS)
        if self._enable_nmea_gga:
            self._enable_msg(UBX_CLASS_NMEA, UBX_ID_GGA)

    def _enable_msg(self, message_class: int, message_id: int, rate: int = 1) -> None:
        # CFG-MSG v0 rates: I2C, UART1, UART2, USB, SPI, reserved.
        payload = bytes([message_class, message_id, 0, 0, 0, rate, 0, 0])
        message = _build_ubx(UBX_CLASS_CFG, UBX_ID_CFG_MSG, payload)
        with self._serial_lock:
            self._ser.write(message)
        time.sleep(0.05)

    def _on_nav_pvt(self, payload: bytes) -> None:
        if len(payload) < 84:
            return

        year = struct.unpack_from("<H", payload, PVT_YEAR)[0]
        month = payload[PVT_MONTH]
        day = payload[PVT_DAY]
        hour = payload[PVT_HOUR]
        minute = payload[PVT_MIN]
        sec = payload[PVT_SEC]
        valid = payload[PVT_VALID]
        fix_type = payload[PVT_FIXTYPE]
        flags = payload[PVT_FLAGS]
        numsv = payload[PVT_NUMSV]
        lon_raw = struct.unpack_from("<i", payload, PVT_LON)[0]
        lat_raw = struct.unpack_from("<i", payload, PVT_LAT)[0]
        hmsl = struct.unpack_from("<i", payload, PVT_HMSL)[0]
        hacc = struct.unpack_from("<I", payload, PVT_HACC)[0]
        vacc = struct.unpack_from("<I", payload, PVT_VACC)[0]
        gspeed = struct.unpack_from("<i", payload, PVT_GSPEED)[0]
        heading = struct.unpack_from("<i", payload, PVT_HEADMOT)[0]

        gnss_fix_ok = flags & 0x01
        diff_soln = (flags >> 1) & 0x01
        carr_soln = (flags >> 6) & 0x03

        lat = lat_raw * 1e-7
        lon = lon_raw * 1e-7
        alt_msl = hmsl * 1e-3
        hacc_m = hacc * 1e-3
        vacc_m = vacc * 1e-3
        utc = ""
        if valid & 0x03:
            utc = f"{year:04d}-{month:02d}-{day:02d} {hour:02d}:{minute:02d}:{sec:02d} UTC"

        with self._state_lock:
            self._last_pvt = {
                "utc": utc,
                "fix_type": fix_type,
                "flags": flags,
                "gnss_fix_ok": gnss_fix_ok,
                "diff_soln": diff_soln,
                "carr_soln": carr_soln,
                "numsv": numsv,
                "lat": lat if gnss_fix_ok else None,
                "lon": lon if gnss_fix_ok else None,
                "alt_msl": alt_msl if gnss_fix_ok else None,
                "hacc_m": hacc_m,
                "vacc_m": vacc_m,
            }

        now = self.get_clock().now().to_msg()

        fix = NavSatFix()
        fix.header.stamp = now
        fix.header.frame_id = self._frame
        fix.status.status = _nav_status(gnss_fix_ok, diff_soln, carr_soln)
        fix.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS

        if gnss_fix_ok:
            fix.latitude = lat
            fix.longitude = lon
            fix.altitude = alt_msl
        else:
            fix.latitude = float("nan")
            fix.longitude = float("nan")
            fix.altitude = float("nan")

        h_var = hacc_m * hacc_m
        v_var = vacc_m * vacc_m
        fix.position_covariance = [
            h_var,
            0.0,
            0.0,
            0.0,
            h_var,
            0.0,
            0.0,
            0.0,
            v_var,
        ]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._pub_fix.publish(fix)

        vel = TwistStamped()
        vel.header.stamp = now
        vel.header.frame_id = self._frame
        speed_ms = gspeed * 1e-3
        heading_rad = math.radians(heading * 1e-5)
        vel.twist.linear.x = speed_ms * math.cos(heading_rad)
        vel.twist.linear.y = speed_ms * math.sin(heading_rad)
        self._pub_vel.publish(vel)

        if gnss_fix_ok and speed_ms >= self._heading_min_speed:
            self._publish_heading(now, heading_rad)

        self._log_diag_if_due()

    def _publish_heading(self, stamp, heading_true_rad: float) -> None:
        # PVT_HEADMOT는 진북(true north) 기준 시계방향 각도(compass bearing)이고
        # ROS/ENU 관례는 동쪽(X축) 기준 반시계방향이므로 변환이 필요하다.
        # 정지/저속 상태에서는 위성 움직임 기반 heading이 노이즈로 흔들리므로
        # heading_min_speed_mps 이상일 때만(호출부에서 게이팅) 발행한다.
        yaw_ros = math.atan2(
            math.sin((math.pi / 2.0) - heading_true_rad),
            math.cos((math.pi / 2.0) - heading_true_rad),
        )
        self._last_gps_heading_yaw = yaw_ros

        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "map"
        pose.pose.pose.orientation.z = math.sin(yaw_ros / 2.0)
        pose.pose.pose.orientation.w = math.cos(yaw_ros / 2.0)

        covariance = [0.0] * 36
        covariance[35] = self._heading_yaw_variance
        pose.pose.covariance = covariance

        self._pub_heading.publish(pose)

    def _visual_odom_callback(self, msg: Odometry) -> None:
        self._visual_x = msg.pose.pose.position.x
        self._visual_y = msg.pose.pose.position.y
        orientation = msg.pose.pose.orientation
        self._visual_yaw = math.atan2(
            2.0 * (orientation.w * orientation.z),
            1.0 - 2.0 * (orientation.z * orientation.z),
        )

    def _publish_visual_heading(self) -> None:
        """Publish a Foxglove-only arrow continuously, without EKF feedback."""
        yaw = (
            self._last_gps_heading_yaw
            if self._last_gps_heading_yaw is not None
            else self._visual_yaw
        )
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = self._visual_x
        pose.pose.pose.position.y = self._visual_y
        pose.pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.pose.orientation.w = math.cos(yaw / 2.0)
        pose.pose.covariance[35] = self._heading_yaw_variance
        self._pub_heading_visual.publish(pose)

    def _on_nav_status(self, payload: bytes) -> None:
        if len(payload) < 16:
            return

        itow = struct.unpack_from("<I", payload, STA_ITOW)[0]
        gpsfix = payload[STA_GPSFIX]
        flags = payload[STA_FLAGS]
        fixstat = payload[STA_FIXSTAT]
        ttff = struct.unpack_from("<I", payload, STA_TTFF)[0]
        msss = struct.unpack_from("<I", payload, STA_MSSS)[0]

        with self._state_lock:
            self._last_status = {
                "itow": itow,
                "gpsfix": gpsfix,
                "flags": flags,
                "fix_ok": flags & 0x01,
                "diff_soln": (flags >> 1) & 0x01,
                "fixstat": fixstat,
                "diff_corr": fixstat & 0x01,
                "ttff": ttff,
                "msss": msss,
            }

    def _on_gga(self, sentence: str) -> None:
        parts = sentence.split(",")
        if len(parts) < 10:
            return

        with self._state_lock:
            self._last_gga_raw = sentence.strip() + "\r\n"
            self._last_gga_quality = parts[6]
            self._last_gga_numsv = parts[7]
            self._last_gga_hdop = parts[8]

    def _get_gga_raw(self) -> str:
        with self._state_lock:
            return self._last_gga_raw

    def _set_ntrip_status(self, status: str) -> None:
        with self._state_lock:
            self._ntrip_status = status

    def _update_ntrip_stream_status(self) -> None:
        with self._state_lock:
            self._ntrip_status = (
                f"RTCM {self._ntrip_bytes} bytes, GGA sent {self._ntrip_gga_count}"
            )

    def _log_diag_if_due(self) -> None:
        now = time.monotonic()
        if now - self._last_diag_log < self._diag_log_interval:
            return
        self._last_diag_log = now

        with self._state_lock:
            pvt = dict(self._last_pvt)
            sta = dict(self._last_status)
            gga_quality = self._last_gga_quality
            gga_numsv = self._last_gga_numsv
            gga_hdop = self._last_gga_hdop
            ntrip_status = self._ntrip_status
            ntrip_bytes = self._ntrip_bytes
            ntrip_gga_count = self._ntrip_gga_count

        if not pvt:
            return

        rtk = _rtk_state(
            pvt.get("gnss_fix_ok", 0),
            pvt.get("diff_soln", 0),
            pvt.get("carr_soln", 0),
        )
        status_bits = ""
        if sta:
            status_bits = (
                f", status_fix={_fix_type_string(sta.get('gpsfix', 0))}, "
                f"status_diff={sta.get('diff_soln')}, diff_corr={sta.get('diff_corr')}"
            )

        self.get_logger().info(
            "GPS diag: "
            f"pvt={rtk}, fix={_fix_type_string(pvt.get('fix_type', 0))}, "
            f"numsv={pvt.get('numsv')}, hacc={pvt.get('hacc_m'):.3f}m, "
            f"vacc={pvt.get('vacc_m'):.3f}m, gga_quality={gga_quality}, "
            f"gga_numsv={gga_numsv}, gga_hdop={gga_hdop}, "
            f"ntrip='{ntrip_status}', rtcm_bytes={ntrip_bytes}, "
            f"gga_sent={ntrip_gga_count}{status_bits}"
        )

    def destroy_node(self):
        self.get_logger().info("Stopping GPS node...")
        self._stop.set()
        if hasattr(self, "_t_ntrip"):
            self._t_ntrip.join(timeout=2)
        if hasattr(self, "_t_reader"):
            self._t_reader.join(timeout=2)
        if self._ser is not None and self._ser.is_open:
            self._ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GpsNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        print(f"[gps_node] error: {exc}")
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
