"""Ed25519 signatures (RFC 8032) in plain Python (2026-12-24).

Updates are signed: the GCS installs nothing that was not signed with the AERIXIS key. The Python inside the Windows
installer has no crypto library, so the check is written out here and tested against one (tests/test_updater.py).
verify() handles public data only. sign() is for the release tool on the maker's own computer, not for a server: its run
time depends on the key.
"""
import hashlib

P = 2 ** 255 - 19
L = 2 ** 252 + 27742317777372353535851937790883648493
D = -121665 * pow(121666, P - 2, P) % P
ROOT = pow(2, (P - 1) // 4, P)


def _sha(data):
    return int.from_bytes(hashlib.sha512(data).digest(), 'little')


def _x(y, sign):
    if y >= P:
        return None
    x2 = (y * y - 1) * pow(D * y * y + 1, P - 2, P) % P
    if x2 == 0:
        return None if sign else 0
    x = pow(x2, (P + 3) // 8, P)
    if (x * x - x2) % P:
        x = x * ROOT % P
    if (x * x - x2) % P:
        return None
    return P - x if x & 1 != sign else x


def _add(a, b):
    m, n = (a[1] - a[0]) * (b[1] - b[0]) % P, (a[1] + a[0]) * (b[1] + b[0]) % P
    c, d = 2 * a[3] * b[3] * D % P, 2 * a[2] * b[2] % P
    e, f, g, h = n - m, d - c, d + c, n + m
    return e * f % P, g * h % P, f * g % P, e * h % P


def _times(k, point):
    out = (0, 1, 1, 0)
    while k:
        if k & 1:
            out = _add(out, point)
        point = _add(point, point)
        k >>= 1
    return out


_BY = 4 * pow(5, P - 2, P) % P
_BX = _x(_BY, 0)
BASE = (_BX, _BY, 1, _BX * _BY % P)


def _pack(point):
    z = pow(point[2], P - 2, P)
    x, y = point[0] * z % P, point[1] * z % P
    return (y | (x & 1) << 255).to_bytes(32, 'little')


def _unpack(data):
    n = int.from_bytes(data, 'little')
    y = n & (1 << 255) - 1
    x = _x(y, n >> 255)
    return None if x is None else (x, y, 1, x * y % P)


def _secret(seed):
    digest = hashlib.sha512(seed).digest()
    a = int.from_bytes(digest[:32], 'little')
    return (a & (1 << 254) - 8) | 1 << 254, digest[32:]


def public_key(seed):
    return _pack(_times(_secret(seed)[0], BASE))


def sign(seed, message):
    a, prefix = _secret(seed)
    public = _pack(_times(a, BASE))
    r = _sha(prefix + message) % L
    big_r = _pack(_times(r, BASE))
    s = (r + _sha(big_r + public + message) % L * a) % L
    return big_r + s.to_bytes(32, 'little')


def verify(public, message, signature):
    """True only for a genuine signature of exactly this message."""
    if len(public) != 32 or len(signature) != 64:
        return False
    a, r = _unpack(public), _unpack(signature[:32])
    s = int.from_bytes(signature[32:], 'little')
    if a is None or r is None or s >= L:
        return False
    k = _sha(signature[:32] + public + message) % L
    left, right = _times(s, BASE), _add(r, _times(k, a))
    return (left[0] * right[2] - right[0] * left[2]) % P == 0 and (left[1] * right[2] - right[1] * left[2]) % P == 0
