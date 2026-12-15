"""Host-side access to the chip's register bus.

The chip's host port is SPI: one command byte {read, addr[6:0]}, then 4-byte big-endian words.
`Host` builds those transactions on top of any link with a `spi(bytes) -> bytes` method:

- `BridgeLink`: the LED board (laptop USB -> ESP32 -> FPGA host_bridge -> SPI), 1 Mbaud frames
  0x5A n bytes... -> 0xA5 n miso...
- the cocotb tests drive the SPI pins directly and share the framing helpers below.
"""

from . import config as R

MAX_WORDS = 63          # one bridge frame carries at most 255 bytes


def write_bytes(addr, words):
    return bytes([addr & 0x7F]) + b''.join((w & 0xFFFFFFFF).to_bytes(4, 'big') for w in words)


def read_bytes(addr, n):
    return bytes([0x80 | (addr & 0x7F)]) + bytes(4 * n)


def decode_words(miso, n):
    d = miso[1:]
    return [int.from_bytes(d[4 * i:4 * i + 4], 'big') for i in range(n)]


class Host:
    def __init__(self, link):
        self.link = link

    def write(self, addr, words):
        if isinstance(words, int):
            words = [words]
        words = list(words)
        for i in range(0, len(words), MAX_WORDS):
            self.link.spi(write_bytes(addr, words[i:i + MAX_WORDS]))

    def read(self, addr, n=1):
        out = []
        while len(out) < n:
            k = min(MAX_WORDS, n - len(out))
            out += decode_words(self.link.spi(read_bytes(addr, k)), k)
        return out if n > 1 else out[0]

    def load(self, engine, cfg, program=None):
        for addr, words in R.load_writes(engine, cfg, program):
            self.write(addr, words)

    def status(self, engine):
        s = (self.read(R.STATUS) >> (4 * engine)) & 0xF
        return dict(rx_empty=bool(s & 1), rx_full=bool(s & 2), tx_empty=bool(s & 4), tx_full=bool(s & 8))

    def send(self, engine, values):
        """Push values into an engine's TX FIFO, waiting while it is full."""
        for v in values:
            while self.status(engine)['tx_full']:
                pass
            self.write(R.TXF(engine), v)

    def recv(self, engine, max_n=64):
        """Pop whatever is in an engine's RX FIFO (up to max_n values; bounded, so a busy bus
        that refills the FIFO as fast as it is read cannot keep this loop going forever)."""
        out = []
        while max_n is None or len(out) < max_n:
            if self.status(engine)['rx_empty']:
                break
            out.append(self.read(R.RXF(engine)))
        return out


def serial_timeout():
    import serial
    return serial.SerialTimeoutException


class BridgeLink:
    """LED board link: ESP32 USB serial, raw bytes passed through to the FPGA's host_bridge.
    Messages from the bridge are (type, length, payload); type 0xA8 carries stream words."""

    def __init__(self, port, baud=1_000_000, timeout=1.0):
        import serial  # pyserial
        # Open with DTR and RTS held low. The ESP32-C3's USB port resets the chip on some DTR/RTS
        # changes (that is how the flasher gets in), and the default open/close toggles them: a
        # second command run right after the first could find the ESP32 restarted, or stuck in
        # its ROM bootloader, and get no reply.
        self.ser = serial.Serial(write_timeout=2.0)
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, baud, timeout
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.stream = []          # (engine, word) received in stream mode
        self._buf, self._pos = bytearray(), 0   # bytes read from the port, not parsed yet
        self._wait_ready()

    def flush_input(self):
        self.ser.reset_input_buffer()
        self._buf, self._pos = bytearray(), 0

    def _probe(self, seconds):
        import time
        t0 = time.time()
        while time.time() - t0 < seconds:
            self.flush_input()
            try:
                self.ser.write(bytes([0x5A, 5, 0x80]) + bytes(4))
                self._expect(0xA5)
                return True
            except (TimeoutError, serial_timeout()):
                pass
        return False

    def _wait_ready(self):
        """Ask for the chip ID until the bridge answers. If it does not, restart the ESP32 normally
        (RTS pulse with DTR low = run the firmware, not the bootloader) and wait for it to load
        the FPGA again."""
        import time
        old = self.ser.timeout
        self.ser.timeout = 0.3
        try:
            if not self._probe(1.5):
                self.ser.dtr = False
                self.ser.rts = True
                time.sleep(0.1)
                self.ser.rts = False
                if not self._probe(15.0):
                    raise TimeoutError('the board did not answer, even after restarting the ESP32: '
                                       'unplug and replug the USB-C cable')
            time.sleep(0.3)           # let any late answer to an earlier try arrive, then drop it
            self.flush_input()
            self.stream = []
        finally:
            self.ser.timeout = old

    def _read(self, n):
        # bulk reads: a busy stream is ~14,000 messages a second, too many for one read call each
        # (the ESP32 drops bytes when the laptop falls behind)
        while len(self._buf) - self._pos < n:
            want = n - (len(self._buf) - self._pos)
            b = self.ser.read(max(want, min(self.ser.in_waiting, 1 << 16)))
            if not b:
                raise TimeoutError('no reply from the board')
            if self._pos > 1 << 16:
                del self._buf[:self._pos]
                self._pos = 0
            self._buf += b
        out = bytes(self._buf[self._pos:self._pos + n])
        self._pos += n
        return out

    LENGTHS = {0xA6: 1, 0xA7: 0, 0xA8: 5}

    def _message(self):
        """One message. Bytes that cannot start one (ESP32 boot text, or a message cut short by
        dropped bytes) are skipped, so the link finds its feet again instead of failing."""
        while True:
            t = self._read(1)[0]
            if not 0xA5 <= t <= 0xA8:
                continue
            n = self._read(1)[0]
            if self.LENGTHS.get(t, n) != n:
                self._pos -= 1             # n may be the start of the next message
                continue
            return t, self._read(n)

    def _expect(self, kind):
        while True:
            t, payload = self._message()
            if t == 0xA8:
                self.stream.append((payload[0], int.from_bytes(payload[1:5], 'big')))
            elif t == kind:
                return payload

    def spi(self, data):
        assert 0 < len(data) < 256
        self.ser.write(bytes([0x5A, len(data)]) + data)
        got = self._expect(0xA5)
        if len(got) != len(data):
            raise IOError('bad reply length from the board')
        return got

    def reset_chip(self):
        self.ser.write(b'\x5B')
        self._expect(0xA7)

    def irq(self):
        self.ser.write(b'\x5C')
        return self._expect(0xA6)[0]

    def stream_on(self, mask):
        """Let the bridge pop the RX FIFOs of the engines in mask by itself (0 = stop)."""
        self.ser.write(bytes([0x5D, mask & 7]))

    def poll_stream(self, timeout=0.05):
        """Collect stream words that have arrived (waits up to timeout for the first)."""
        import time
        old = self.ser.timeout
        self.ser.timeout = timeout
        t_end = time.time() + max(timeout, 0.02)
        try:
            # bounded: on a busy bus the stream never stops, so return what arrived in time
            while (self.ser.in_waiting or len(self._buf) > self._pos or not self.stream) and time.time() < t_end:
                try:
                    t, payload = self._message()
                except TimeoutError:
                    break
                if t == 0xA8:
                    self.stream.append((payload[0], int.from_bytes(payload[1:5], 'big')))
        finally:
            self.ser.timeout = old
        out, self.stream = self.stream, []
        return out
