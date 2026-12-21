import struct
import zlib


def to_png(picture):
    """Pack a picture as a PNG file that a browser can show.

    Args:
        picture: Red, green and blue from 0 to 255 for each row and column. Row 0 becomes the top.

    Returns:
        The bytes of the file.
    """
    height, width, _ = picture.shape
    rows = b"".join(b"\0" + row.tobytes() for row in picture)  # 0 = this row is stored as it is
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)  # 8 bits per color, 2 = red, green and blue
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 1)) + chunk(b"IEND", b"")


def chunk(name, data):
    """One part of a PNG file: its length, name, data and checksum."""
    return struct.pack(">I", len(data)) + name + data + struct.pack(">I", zlib.crc32(name + data))
