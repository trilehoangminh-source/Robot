"""Transport-independent Binary V1.0 frame extractor."""
import binascii

def extract_frames(buffer):
    frames = []
    while len(buffer) >= 2:
        if buffer[:2] != b'\xAA\x55':
            del buffer[0]
            continue
        if len(buffer) < 6:
            break
        if buffer[2] != 1 or buffer[5] > 128:
            del buffer[0]
            continue
        size = 8 + buffer[5]
        if len(buffer) < size:
            break
        frame = bytes(buffer[:size])
        if binascii.crc_hqx(frame[2:-2], 0xFFFF) != int.from_bytes(frame[-2:], 'little'):
            del buffer[0]
            continue
        frames.append(frame)
        del buffer[:size]
    return frames

