"""USB serial link to the ESP-NOW gateway (QSerialPort, event driven).

readyRead -> FrameParser (sync 0xAA 0x55, LEN, CRC8) -> decode_payload ->
packetReceived(packet). The demo robot feeds the same parser through
feed_bytes(), so demo mode exercises the whole receive path.
send_payload() writes a command frame to the gateway (same framing).
"""
from __future__ import annotations

import time

from PySide6.QtCore import QObject, QIODevice, Signal
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo

from protocol import FrameParser, GatewayInfo, decode_payload, encode_frame


def list_ports() -> list[tuple[str, str]]:
    """[(port name, label)] e.g. ('ttyUSB0', 'ttyUSB0 - CP2102 USB to UART')."""
    out = []
    for info in QSerialPortInfo.availablePorts():
        label = info.portName()
        if info.description():
            label += f"  -  {info.description()}"
        out.append((info.portName(), label))
    return out


class SerialManager(QObject):
    packetReceived = Signal(object)        # protocol dataclass
    connectionChanged = Signal(bool)       # port open / closed
    errorText = Signal(str)                # human readable error
    crcError = Signal(int)                 # total CRC errors so far

    def __init__(self, parent=None):
        super().__init__(parent)
        self.port = QSerialPort(self)
        self.port.readyRead.connect(self._on_ready_read)
        self.port.errorOccurred.connect(self._on_error)
        self.parser = FrameParser()
        self.packets = 0
        self.decode_errors = 0
        self.lost = 0                       # robot packets missing (seq gaps)
        self._last_seq: int | None = None
        self._rate_count = 0
        self._rate_t0 = time.monotonic()
        self.rate = 0.0                     # packets per second

    # ---------------------------------------------------------------- port
    def is_open(self) -> bool:
        return self.port.isOpen()

    def open(self, port_name: str, baud: int) -> bool:
        self.close()
        self.port.setPortName(port_name)
        self.port.setBaudRate(baud)
        self.port.setDataBits(QSerialPort.DataBits.Data8)
        self.port.setParity(QSerialPort.Parity.NoParity)
        self.port.setStopBits(QSerialPort.StopBits.OneStop)
        self.port.setFlowControl(QSerialPort.FlowControl.NoFlowControl)
        self.port.setReadBufferSize(0)      # unlimited; we drain on every readyRead
        if not self.port.open(QIODevice.OpenModeFlag.ReadWrite):   # write: commands to the robot
            msg = f"Không mở được {port_name}: {self.port.errorString()}"
            if self.port.error() == QSerialPort.SerialPortError.PermissionError or "busy" in msg.lower():
                msg += (" - Cổng đang bị chương trình khác giữ: đóng Serial Monitor/Plotter của "
                        "Arduino IDE (nó tự nối lại khi cắm USB), hoặc chờ ~10 s sau khi cắm rồi thử lại.")
            self.errorText.emit(msg)
            return False
        # ESP32 auto-reset circuit: RTS low first, then DTR low -> no reset, no boot mode.
        self.port.setRequestToSend(False)
        self.port.setDataTerminalReady(False)
        self.port.clear()
        self.reset_stats()
        self.connectionChanged.emit(True)
        return True

    def send_payload(self, payload: bytes) -> bool:
        """One command payload -> [AA 55 LEN payload CRC] to the gateway."""
        if not self.port.isOpen():
            return False
        frame = encode_frame(payload)
        return self.port.write(frame) == len(frame)

    def close(self):
        if self.port.isOpen():
            self.port.close()
            self.connectionChanged.emit(False)

    # ---------------------------------------------------------------- stats
    def reset_stats(self):
        self.parser = FrameParser()
        self.packets = 0
        self.decode_errors = 0
        self.lost = 0
        self._last_seq = None
        self._rate_count = 0
        self._rate_t0 = time.monotonic()
        self.rate = 0.0

    def update_rate(self) -> float:
        now = time.monotonic()
        dt = now - self._rate_t0
        if dt >= 1.0:
            self.rate = self._rate_count / dt
            self._rate_count = 0
            self._rate_t0 = now
        return self.rate

    @property
    def crc_errors(self) -> int:
        return self.parser.crc_errors

    # ---------------------------------------------------------------- receive
    def _on_ready_read(self):
        self.feed_bytes(bytes(self.port.readAll().data()))

    def feed_bytes(self, data: bytes):
        before = self.parser.crc_errors
        for payload in self.parser.feed(data):
            try:
                pkt = decode_payload(payload)
            except ValueError:
                self.decode_errors += 1
                continue
            self.packets += 1
            self._rate_count += 1
            if not isinstance(pkt, GatewayInfo):
                self._track_seq(pkt.seq)
            self.packetReceived.emit(pkt)
        if self.parser.crc_errors != before:
            self.crcError.emit(self.parser.crc_errors)

    def _track_seq(self, seq: int):
        if self._last_seq is not None:
            gap = (seq - self._last_seq - 1) & 0xFFFF
            if 0 < gap < 1000:              # bigger jump = robot rebooted
                self.lost += gap
        self._last_seq = seq

    def _on_error(self, err):
        if err == QSerialPort.SerialPortError.NoError or not self.port.isOpen():
            return   # errors while opening are reported once by open()
        if err == QSerialPort.SerialPortError.ResourceError:   # unplugged
            self.errorText.emit("Mất kết nối cổng serial (rút cáp?)")
            self.close()
        elif err != QSerialPort.SerialPortError.TimeoutError:
            self.errorText.emit(f"Lỗi serial: {self.port.errorString()}")
