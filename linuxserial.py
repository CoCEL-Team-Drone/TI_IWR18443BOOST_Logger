"""Bounded, exclusive Linux UART access for the XDS110 and FC."""


class Port:
    def __init__(self, name, baud):
        try:
            import serial
        except ImportError as error:
            raise OSError("Install python3-serial to open Linux serial devices") from error

        self.port = serial.Serial(
            port=None, baudrate=baud, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
            timeout=0.04, write_timeout=0.3, exclusive=True,
            xonxoff=False, rtscts=False, dsrdtr=False,
        )
        self.port.dtr = False
        self.port.rts = False
        self.port.port = name
        try:
            self.port.open()
        except BaseException:
            self.port.close()
            raise

    def read(self, count):
        if count <= 0:
            return b""
        # Wait at most 40 ms for the first byte, then consume buffered data.
        available = self.port.in_waiting
        if available:
            return self.port.read(min(count, available))
        first = self.port.read(1)
        if first and count > 1:
            first += self.port.read(min(count - 1, self.port.in_waiting))
        return first

    def write(self, data):
        if self.port.write(data) != len(data):
            raise TimeoutError(f"Incomplete serial write to {self.port.port}")

    def close(self):
        self.port.close()
