# main.py - gateway ESP-NOW <-> USB cho HMI Mouse_MAKER_2026 (bản MicroPython của
# gateway_espnow/gateway_espnow.ino). Giao thức giữ nguyên:
#
#   Robot -> PC: mỗi gói ESP-NOW nhận được ghi ra USB thành một khung
#       [0xAA][0x55][LEN][PAYLOAD (LEN = 1..250 byte)][CRC8]
#   CRC8 = CRC-8/ATM (đa thức 0x07, init 0x00) trên LEN + PAYLOAD.
#   Mỗi HEARTBEAT_MS gateway gửi thêm gói của chính nó (msg_type 0x10, 21 byte) có MAC
#   của gateway để chép vào TELEM_GATEWAY_MAC của robot.
#
#   PC -> robot: HMI ghi lệnh (PacketCommand, msg_type 0x20) cùng kiểu khung. Gateway
#   kiểm tra CRC rồi gửi payload tới robot: unicast tới MAC của gói robot gần nhất
#   (ESP-NOW có ACK + gửi lại), hoặc broadcast khi chưa nhận được gói nào của robot.
#
# Cổng USB của MicroPython chính là REPL (UART0, 115200 baud trên ESP32 thường):
#   - chọn 115200 trong HMI (ESP32-S2/S3/C3 dùng USB CDC thì baud nào cũng được);
#   - USB chỉ chở khung nhị phân, firmware không print() gì sau khi chạy;
#   - Ctrl-C bị tắt (byte 0x03 có thể nằm trong một lệnh). Để về REPL (nạp lại tệp):
#     nhấn nút BOOT (GPIO0), hoặc gửi hai byte 0x03 liền nhau ngoài khung
#     (Thonny / mpremote làm vậy khi bấm Stop / kết nối), hoặc giữ BOOT lúc reset.
import struct

WIFI_CHANNEL = 1          # Phải trùng TELEM_WIFI_CHANNEL của robot (config.py).
HEARTBEAT_MS = 1000
SERIAL_BAUD = 115200      # Đổi (vd 921600) chỉ khi chắc chắn bản MicroPython cho phép đổi baud REPL.
FILTER_ROBOT_MAC = None   # vd b"\x24\x6f\x28\x00\x00\x00": chỉ chuyển gói của robot này.
ESPNOW_RXBUF = 8192       # Bộ đệm nhận ESP-NOW (mặc định 526 byte chỉ đủ ~2 gói lớn).
EXIT_PIN = 0              # Nút BOOT.

MSG_GATEWAY = 0x10
MSG_COMMAND = 0x20
MAX_PAYLOAD = 250
GATEWAY_FMT = "<BB6sBIII"  # PacketGatewayInfo, 21 byte
BROADCAST = b"\xff\xff\xff\xff\xff\xff"


def crc8(data, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frame(payload):
    n = len(payload)
    return bytes((0xAA, 0x55, n)) + bytes(payload) + bytes((crc8(payload, crc8((n,))),))


class ExitToRepl(Exception):
    pass


class Gateway:
    """Logic của gateway, tách khỏi phần cứng để chạy thử được trên PC.
    e: đối tượng espnow.ESPNow; out(bytes): ghi ra USB; ticks_ms(): đồng hồ ms."""

    def __init__(self, e, out, my_mac, ticks_ms, espnow_ok=True, ticks_diff=None):
        self.e = e
        self.ticks_diff = ticks_diff or (lambda a, b: a - b)
        self.out = out
        self.my_mac = bytes(my_mac)
        self.ticks_ms = ticks_ms
        self.espnow_ok = espnow_ok
        self.rx_ok = 0
        self.rx_dropped = 0
        self.robot_mac = None          # Học từ gói robot
        self.peer_mac = None           # Robot đã add_peer
        self.state = 0                 # Bộ tách khung lệnh từ USB (giống readSerialCommands)
        self.buf = bytearray()
        self.need = 0
        self.ctrl_c = 0
        self.last_hb = ticks_ms()

    # ---------------------------------------------------------------- robot -> USB
    def on_packet(self, mac, msg):
        n = len(msg)
        if n <= 0 or n > MAX_PAYLOAD:
            return
        if FILTER_ROBOT_MAC is not None and bytes(mac) != FILTER_ROBOT_MAC:
            return
        if self.robot_mac != mac:
            self.robot_mac = bytes(mac)
        self.out(frame(msg))
        self.rx_ok += 1

    def heartbeat(self):
        dropped = self.rx_dropped
        try:
            dropped += self.e.stats()[4]   # rx_dropped_packets của ESP-NOW (bộ đệm nhận đầy)
        except Exception:
            pass
        p = struct.pack(GATEWAY_FMT, MSG_GATEWAY, 0x01 if self.espnow_ok else 0x00, self.my_mac,
                        WIFI_CHANNEL, self.ticks_ms() & 0xFFFFFFFF, self.rx_ok & 0xFFFFFFFF,
                        dropped & 0xFFFFFFFF)
        self.out(frame(p))

    def poll_heartbeat(self):
        now = self.ticks_ms()
        if self.ticks_diff(now, self.last_hb) >= HEARTBEAT_MS:
            self.last_hb = now
            self.heartbeat()

    # ---------------------------------------------------------------- USB -> robot
    def send_to_robot(self, payload):
        if not self.espnow_ok:
            return
        e = self.e
        if self.robot_mac is not None and self.peer_mac != self.robot_mac:
            mac = self.robot_mac
            try:
                e.add_peer(mac, channel=WIFI_CHANNEL)
            except OSError:
                pass                   # Đã có peer
            self.peer_mac = mac
        try:
            e.send(self.peer_mac if self.peer_mac is not None else BROADCAST, payload, False)
        except OSError:
            pass                       # Bộ đệm đầy: HMI tự gửi lại lệnh chưa được trả lời

    def on_serial_byte(self, b):
        """[AA][55][LEN][PAYLOAD][CRC8]; chỉ chuyển payload msg_type 0x20."""
        st = self.state
        if st == 0:
            if b == 0x03:              # Ctrl-C ngoài khung: hai lần liền nhau = về REPL
                self.ctrl_c += 1
                if self.ctrl_c >= 2:
                    raise ExitToRepl()
                return
            self.ctrl_c = 0
            if b == 0xAA:
                self.state = 1
            return
        if st == 1:
            if b == 0x55:
                self.state = 2
            elif b != 0xAA:
                self.state = 0
            return
        if st == 2:
            if b == 0 or b > MAX_PAYLOAD:
                self.state = 0
                return
            self.need = b + 1          # payload + CRC
            self.buf = bytearray((b,))
            self.state = 3
            return
        self.buf.append(b)
        if len(self.buf) == self.need + 1:
            n = self.buf[0]
            payload = bytes(self.buf[1:1 + n])
            if crc8(self.buf[:1 + n]) == self.buf[1 + n] and payload[0] == MSG_COMMAND:
                self.send_to_robot(payload)
            self.state = 0

    def on_serial(self, data):
        for b in data:
            self.on_serial_byte(b)


def main():
    import sys
    import select
    import network
    import espnow
    import micropython
    from machine import Pin
    from time import ticks_ms, ticks_diff, sleep_ms

    boot = Pin(EXIT_PIN, Pin.IN, Pin.PULL_UP)
    if boot.value() == 0:
        print("BOOT held: gateway not started (REPL).")
        return
    if SERIAL_BAUD != 115200:
        try:
            from machine import UART
            UART(0, baudrate=SERIAL_BAUD)
        except Exception:
            pass

    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    try:
        sta.disconnect()
    except Exception:
        pass
    sta.config(channel=WIFI_CHANNEL)
    try:
        sta.config(pm=sta.PM_NONE)    # Luôn nghe: không ngủ modem.
    except Exception:
        pass
    e = espnow.ESPNow()
    try:
        e.config(rxbuf=ESPNOW_RXBUF)
    except Exception:
        pass
    ok = True
    try:
        e.active(True)
        try:
            e.add_peer(BROADCAST)       # Lệnh trước khi biết MAC robot.
        except OSError:
            pass
    except Exception:
        ok = False

    stdout = sys.stdout.buffer if hasattr(sys.stdout, "buffer") else sys.stdout
    stdin = sys.stdin.buffer if hasattr(sys.stdin, "buffer") else sys.stdin
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)

    gw = Gateway(e, stdout.write, sta.config("mac"), ticks_ms, ok, ticks_diff)
    micropython.kbd_intr(-1)           # 0x03 trong lệnh không được ngắt chương trình.
    try:
        gw.heartbeat()
        while True:
            if ok:
                mac, msg = e.irecv(5)  # Chờ tối đa 5 ms một gói rồi lấy hết các gói đang chờ.
                while msg:
                    gw.on_packet(mac, msg)
                    if not e.any():
                        break
                    mac, msg = e.irecv(0)
            else:
                sleep_ms(5)
            while poll.poll(0):
                b = stdin.read(1)
                if not b:
                    break
                gw.on_serial(b)
            gw.poll_heartbeat()
            if boot.value() == 0:
                raise ExitToRepl()
    except ExitToRepl:
        pass
    finally:
        micropython.kbd_intr(3)
    print("\r\nGateway stopped: REPL.")


if __name__ == "__main__":
    main()
