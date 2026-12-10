"""Line protocol to the turret, over a serial port or the PC simulator."""
import subprocess
from dataclasses import dataclass


class LinkError(RuntimeError):
    pass


@dataclass(frozen=True)
class Status:
    mode: str
    pan: float    # commanded position, not measured: these servos give no feedback
    tilt: float
    settled: bool


class TurretLink:
    def __init__(self, transport):
        self.transport = transport

    def _request(self, line):
        reply = self.transport.exchange(line)
        if not reply or reply.startswith("ERR"):
            raise LinkError(f"{line!r} -> {reply!r}")
        return reply

    def ping(self): self._request("PING")
    def mode(self, stand): self._request("MODE STAND" if stand else "MODE WALL")
    def stop(self): self._request("STOP")
    def search(self): self._request("SEARCH")
    def aim(self, pan, tilt): self._request(f"AIM {pan:.2f} {tilt:.2f}")

    def status(self):
        parts = self._request("STATUS").split()
        if len(parts) != 5 or parts[0] != "STATE":
            raise LinkError(f"bad status: {parts}")
        return Status(parts[1], float(parts[2]), float(parts[3]), parts[4] == "1")


class SimTransport:
    """Drives the compiled firmware simulator; time advances only via tick()."""
    def __init__(self, exe):
        self.proc = subprocess.Popen([str(exe)], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True,
                                     creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))

    def exchange(self, line):
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        return self.proc.stdout.readline().strip()

    def tick(self, ms):
        self.exchange(f"TICK {int(ms)}")

    def close(self):
        self.proc.stdin.close()
        self.proc.wait(timeout=5)
        self.proc.stdout.close()


class SerialTransport:
    """Real hardware. Needs `pip install pyserial`. Untested without a board.

    Opening the port may reset the ESP32; wait for it to boot before sending.
    """
    def __init__(self, port, baud=115200, timeout=0.2):
        import serial
        self.port = serial.Serial(port, baud, timeout=timeout)

    def exchange(self, line):
        self.port.reset_input_buffer()
        self.port.write((line + "\n").encode("ascii"))
        return self.port.readline().decode("ascii", "replace").strip()

    def close(self):
        self.port.close()
