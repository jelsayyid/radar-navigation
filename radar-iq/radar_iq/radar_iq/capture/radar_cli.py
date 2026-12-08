"""The AWR1843BOOST's command port: mmWave SDK 3.x demo CLI over the XDS110 USB interface 00.

From radar_navigation/driver/radar_device.py (the on-chip point-cloud parser is left out).
"""
import glob
import time

import serial

PROMPT = ':/>'                     # end of the CLI prompt "mmwDemo:/>"


def find_cli_port():
    """The radar's command port, found by its XDS110 USB identity."""
    ports = sorted(glob.glob('/dev/serial/by-id/*XDS110*-if00*'))
    if len(ports) != 1:
        raise RuntimeError('radar command port not found in /dev/serial/by-id (or more than one '
                           'radar): check the radar USB cable and power, or pass the port')
    return ports[0]


class RadarCli:
    def __init__(self, port):
        # exclusive: refuse to share the radar with another program
        self.serial = serial.Serial(port, 115200, timeout=0.1, exclusive=True)

    def command(self, line, timeout=3.0):
        """Type one command and return the radar's reply, up to its next prompt."""
        # The radar drops characters when a whole line arrives at once, so type it one by one.
        for ch in (line + '\n').encode():
            self.serial.write(bytes([ch]))
            time.sleep(0.001)
        reply, deadline = b'', time.monotonic() + timeout
        while PROMPT.encode() not in reply and time.monotonic() < deadline:
            reply += self.serial.read(self.serial.in_waiting or 1)
        return reply.decode(errors='replace')

    def configure(self, lines):
        """Send .cfg lines; raise on the first one the radar does not acknowledge with Done."""
        self.serial.reset_input_buffer()
        if PROMPT not in self.command('', timeout=1.0):
            raise RuntimeError('radar is not answering on its command port; '
                               'check its 5 V power or press its NRST button')
        for line in lines:
            reply = self.command(line, timeout=10.0 if line.startswith('sensorStart') else 3.0)
            if 'Done' not in reply and line.split()[0] not in ('sensorStop', 'flushCfg'):
                raise RuntimeError(f'radar rejected "{line}": {reply.strip()}')

    def close(self):
        self.serial.close()
