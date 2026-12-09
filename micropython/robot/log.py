# log.py - đối tượng Log (DualLog của mouse.h): in ra USB và gửi lên HMI qua ESP-NOW.
# Dòng log của các đoạn chạy KHÔNG dừng (vào cua, đi tiếp) được giữ lại (V2DeferLog)
# và chỉ in khi robot dừng, vì in ra serial có thể chặn vòng điều khiển 10-20 ms.
import config as C

DEFER_MAX = 4096


class Logger:
    def __init__(self):
        self.sink = None          # telem.log_write(text), gắn sau khi ESP-NOW chạy
        self._defer = []
        self._defer_len = 0
        self._dropped = 0

    def write(self, text):
        if C.LOG_USB:
            print(text, end="")
        if self.sink is not None:
            self.sink(text)

    def __call__(self, text=""):
        """Log.println(text)."""
        self.write(text + "\n")

    def line(self, text, deferred=False):
        """Một dòng, giữ lại nếu deferred (robot còn đang chạy)."""
        if not deferred:
            self.write(text + "\n")
            return
        n = len(text) + 1
        if self._defer_len + n > DEFER_MAX:
            self._dropped += n
            return
        self._defer.append(text)
        self._defer_len += n

    def flush(self):
        """v2FlushLog(): in các dòng đã giữ lại."""
        if self._defer:
            for t in self._defer:
                self.write(t + "\n")
            self._defer = []
            self._defer_len = 0
        if self._dropped:
            self.write("(log: %d bytes dropped)\n" % self._dropped)
            self._dropped = 0


log = Logger()
