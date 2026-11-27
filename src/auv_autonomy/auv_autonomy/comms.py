"""Flare-order communication protocol (rulebook: order given after Navigation;
the team relays it with its own communication equipment).

Frame (ASCII, NMEA-style): $SAUVC,ORDER,R-B-Y*hh  where hh = XOR of the bytes
between '$' and '*'. Payload: the three letters R, Y, B, each exactly once,
joined by '-'. All six permutations are valid.
"""
import itertools

VALID_ORDERS = tuple('-'.join(p) for p in itertools.permutations('RYB'))
LABELS = {'R': 'red_flare', 'Y': 'yellow_flare', 'B': 'blue_flare'}


def checksum(body):
    value = 0
    for byte in body.encode('ascii'):
        value ^= byte
    return '%02X' % value


def encode_order(order):
    order = normalise_order(order)
    body = 'SAUVC,ORDER,' + order
    return '$%s*%s' % (body, checksum(body))


def normalise_order(text):
    order = '-'.join(part.strip().upper() for part in str(text).replace(',', '-').split('-') if part.strip())
    if order not in VALID_ORDERS:
        raise ValueError('flare order must be a permutation of R, Y, B such as R-B-Y: %r' % text)
    return order


def decode_frame(frame):
    """Return the validated order string, or raise ValueError with the reason."""
    frame = str(frame).strip()
    if not frame.startswith('$') or '*' not in frame:
        raise ValueError('not a framed message')
    body, received = frame[1:].rsplit('*', 1)
    if checksum(body) != received.strip().upper()[:2]:
        raise ValueError('checksum mismatch')
    fields = body.split(',')
    if len(fields) != 3 or fields[0] != 'SAUVC' or fields[1] != 'ORDER':
        raise ValueError('unexpected message type')
    return normalise_order(fields[2])


def order_labels(order):
    return [LABELS[letter] for letter in normalise_order(order).split('-')]
