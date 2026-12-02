"""Optional dashboard login. Off unless DASHBOARD_PASSWORD_HASH (or DASHBOARD_PASSWORD) is set.

The password is stored as a salted PBKDF2-SHA256 hash, never in clear:
    cd dashboard && python3 -c 'import auth, getpass; print(auth.hash_password(getpass.getpass()))'

Paste the printed value into .env as DASHBOARD_PASSWORD_HASH.
"""
import base64
import hashlib
import hmac
import os

ITERATIONS = 310_000
PREFIX = 'pbkdf2_sha256'


def hash_password(password, salt=None, iterations=ITERATIONS):
    salt = salt or os.urandom(16)
    digest = hashlib.pbkdf2_hmac('sha256', password.encode(), salt, iterations)
    encode = lambda raw: base64.b64encode(raw).decode()     # noqa: E731
    return f'{PREFIX}${iterations}${encode(salt)}${encode(digest)}'


def verify_password(password, stored):
    """True if `password` matches a hash made by hash_password (constant-time comparison)."""
    try:
        prefix, iterations, salt, digest = stored.split('$')
        if prefix != PREFIX:
            return False
        expected = base64.b64decode(digest)
        actual = hashlib.pbkdf2_hmac('sha256', password.encode(), base64.b64decode(salt), int(iterations))
    except (ValueError, TypeError):
        return False
    return hmac.compare_digest(actual, expected)


def check(password, stored_hash='', plain=''):
    """Login check: prefer the hash; a plain DASHBOARD_PASSWORD is accepted for quick tests."""
    if stored_hash:
        return verify_password(password, stored_hash)
    if plain:
        return hmac.compare_digest(password.encode(), plain.encode())
    return True
