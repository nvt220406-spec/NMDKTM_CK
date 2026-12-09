# main.py - MicroPython tự chạy tệp này sau boot.py. Lỗi không bắt được thì dừng động cơ,
# in lỗi ra USB và (nếu ESP-NOW chạy) lên HMI, rồi về REPL để xem / sửa.
# Muốn vào REPL mà robot không tự chạy: giữ nút 1 lúc cắm điện / reset.
import micropython
micropython.alloc_emergency_exception_buf(128)   # Báo được lỗi trong ngắt encoder (nếu dùng IRQ).

from machine import Pin
import config as C

if Pin(C.BUTTON_1, Pin.IN, Pin.PULL_UP).value() == 0:
    print("Button 1 held at boot: firmware not started (REPL).")
else:
    from app import App
    a = None
    try:
        a = App()
        a.setup()
        while True:
            a.loop_once()
    except KeyboardInterrupt:
        print("Stopped (Ctrl-C).")
    except Exception as ex:
        import sys
        sys.print_exception(ex)
        try:
            from log import log
            log("FIRMWARE ERROR: %r" % ex)
            if a is not None:
                for _ in range(20):
                    a.telem.pump(4)
                    import time
                    time.sleep_ms(10)
        except Exception:
            pass
    finally:
        if a is not None:
            a.motors.stop()
