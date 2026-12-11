"""Separate ADC from the xWR1843 evaluation firmware's CP/CQ trailer."""
from struct import Struct


# ADC as packet 0 and CP/CQ as packet 1, with two LVDS lanes and 16-bit words.
ADC_CP_CQ_CONFIG = (0x0101, 0x020E, 0x4C00, 0x004C)
CP = Struct("<8H")
# Measured on the paired XWR1843 evaluation firmware with four RX channels.
CQ_BYTES = 672


class CpCqLayout:
    def __init__(self, adc_bytes_per_chirp, chirps_per_frame):
        self.adc_bytes_per_chirp = adc_bytes_per_chirp
        self.chirps_per_frame = chirps_per_frame
        self.wire_bytes_per_chirp = adc_bytes_per_chirp + CP.size + CQ_BYTES
        self.wire_bytes_per_frame = chirps_per_frame * self.wire_bytes_per_chirp

    def required_bytes(self, frames):
        # Verify the final chirp's CP tag too. The last CQ block can be truncated.
        return self.wire_bytes_per_frame * frames - CQ_BYTES

    def extract(self, stream, output, frames):
        for frame in range(frames):
            for chirp in range(self.chirps_per_frame):
                start = frame * self.wire_bytes_per_frame + chirp * self.wire_bytes_per_chirp
                stream.seek(start)
                samples = stream.read(self.adc_bytes_per_chirp)
                metadata = stream.read(CP.size)
                # The 2-lane layout sends the channel/profile words followed by
                # chirp numbers, in groups of two receivers. Profile ID is 0.
                count = chirp & 0xFFF
                expected = (0, 1, count, count, 2, 3, count, count)
                if len(samples) != self.adc_bytes_per_chirp or len(metadata) != CP.size or CP.unpack(metadata) != expected:
                    raise ValueError(f"ADC/CP/CQ layout failed at frame {frame + 1}, chirp {chirp + 1}, offset {start}")
                output.write(samples)
