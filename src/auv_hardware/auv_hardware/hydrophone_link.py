"""Hydrophone capture link: STM32 capture board -> ROS /acoustics/pcm.

The low-cost receiver (docs/ACOUSTICS_HARDWARE.md) digitises 4 hydrophone channels
on the STM32 (interleaved ADC sampling, skew corrected on the host from the known
channel order), detects the 45 kHz ping onset with a Goertzel filter and sends a
window around each ping. Frame (same framing/CRC as protocol.py):

    0xA5 0x5A | 0x90 | length u8 ...      (length is the CHUNK length, see below)

Pings are longer than 255 bytes, so a capture is sent as chunks:
  0x90 CAPTURE_HEADER  capture_id u16, sample_rate_hz u32, channels u8, samples_per_channel u16,
                       skew_ns u16 (delay between consecutive channel samples), t_onset_us u32
  0x91 CAPTURE_DATA    capture_id u16, offset u16 (in int16 samples), n x int16 (channel-major)
Samples are 12-bit ADC values centred at 0 (int16). The host assembles chunks, removes
the inter-channel sampling skew by sub-sample delay (FFT phase shift) and publishes a
float HydrophoneFrame (full scale = 1.0).
"""
import struct

import numpy as np

HEADER, DATA, TEXT = 0x90, 0x91, 0x92     # TEXT: one decoded line of the 38 kHz order link


def header_payload(capture_id, sample_rate, channels, samples, skew_ns, onset_us):
    return struct.pack('<HIBHHI', capture_id, int(sample_rate), channels, samples, skew_ns, onset_us)


def data_payload(capture_id, offset, values):
    return struct.pack('<HH', capture_id, offset) + struct.pack('<%dh' % len(values), *values)


def chunks(capture_id, sample_rate, pcm, skew_ns, onset_us=0, chunk=120):
    """Split a channel-major int16 capture into (type, payload) frames (sender side, tests)."""
    pcm = np.asarray(pcm, np.int16)
    channels, samples = pcm.shape
    out = [(HEADER, header_payload(capture_id, sample_rate, channels, samples, skew_ns, onset_us))]
    flat = pcm.ravel()
    for offset in range(0, len(flat), chunk):
        out.append((DATA, data_payload(capture_id, offset, flat[offset:offset + chunk].tolist())))
    return out


def deskew(pcm, sample_rate, skew_ns):
    """Sequential (multiplexed) sampling: channel k is sampled k * skew after channel 0 in
    every scan. Delay channel k by k * skew (FFT phase shift) so all channels refer to
    the channel-0 sampling instants (a 45 kHz TDOA needs better than 1 us alignment)."""
    pcm = np.asarray(pcm, float)
    if not skew_ns:
        return pcm
    n = pcm.shape[1]
    freqs = np.fft.rfftfreq(n, 1. / sample_rate)
    out = np.empty_like(pcm)
    for k in range(pcm.shape[0]):
        delay = k * skew_ns * 1e-9
        out[k] = np.fft.irfft(np.fft.rfft(pcm[k]) * np.exp(-2j * np.pi * freqs * delay), n)
    return out


class CaptureAssembler:
    """Collect HEADER/DATA frames into complete captures."""
    def __init__(self):
        self.current, self.complete, self.dropped = None, [], 0

    def feed(self, kind, payload):
        if kind == HEADER:
            capture_id, rate, channels, samples, skew, onset = struct.unpack('<HIBHHI', payload)
            if self.current is not None:
                self.dropped += 1
            self.current = {'id': capture_id, 'rate': rate, 'channels': channels, 'samples': samples, 'skew': skew,
                            'onset_us': onset, 'data': np.zeros(channels * samples, np.int16), 'filled': 0}
        elif kind == DATA and self.current is not None:
            capture_id, offset = struct.unpack_from('<HH', payload)
            if capture_id != self.current['id']:
                self.dropped += 1
                self.current = None
                return None
            values = np.frombuffer(payload[4:], '<i2')
            self.current['data'][offset:offset + len(values)] = values
            self.current['filled'] += len(values)
            if self.current['filled'] >= len(self.current['data']):
                done, self.current = self.current, None
                pcm = done['data'].reshape(done['channels'], done['samples']).astype(float) / 2048.
                return {'id': done['id'], 'sample_rate': float(done['rate']), 'onset_us': done['onset_us'],
                        'pcm': deskew(pcm, done['rate'], done['skew'])}
        return None
