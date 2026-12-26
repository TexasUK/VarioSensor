# Prints the sensor board's report for 14 seconds. Does not restart it.
# Run with PlatformIO's own Python, which has pyserial.
import time
import serial
from serial.tools import list_ports
start, data, s = time.time(), b"", None
while time.time() - start < 14:
    try:
        if s is None:
            port = next((p.device for p in list_ports.comports() if p.vid == 0x303A), None)
            if not port:
                time.sleep(0.2)
                continue
            s = serial.Serial(port, 115200, timeout=0.2)
        data += s.read(4096)
    except serial.SerialException:
        s = None
        time.sleep(0.3)
print(data.decode("utf8", "replace") or "Sensor board not found, or silent (USB vendor 303A)")
