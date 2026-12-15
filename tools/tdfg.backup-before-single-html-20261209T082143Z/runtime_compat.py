"""Small standard-library helpers supported by Apollo's Python 3.8 runtime."""
import hashlib
from pathlib import Path


def sha256_file(path):
    """Hash the original bytes without loading an entire capture into memory."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def is_relative_to(path, parent):
    """Match Path.is_relative_to's lexical check; callers resolve when needed."""
    try:
        Path(path).relative_to(parent)
    except ValueError:
        return False
    return True
