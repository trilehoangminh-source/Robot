"""UART DMA PING/PONG smoke test; never sends actuator commands.
Install pyserial, then: python uart_ping.py COM5 --seq 0 --count 5 --split
Reconnect does not reset the MCU sequence cache. Supply its next normal SEQ.
"""
import argparse
import binascii
import time


def encode_ping(seq):
    body = bytes((1, 1, seq, 0))
    return b'\xAA\x55' + body + binascii.crc_hqx(body, 0xFFFF).to_bytes(2, 'little')


from binary_v1 import extract_frames


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('port', nargs='?')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--seq', type=int, default=0, help='next normal request sequence, 0..255')
    p.add_argument('--count', type=int, default=5)
    p.add_argument('--split', action='store_true', help='split each frame into two Host writes')
    args = p.parse_args()
    if not 0 <= args.seq <= 255 or args.count < 1:
        p.error('seq must be 0..255 and count must be positive')
    import serial
    if args.baud != 115200:
        p.error('Firmware is configured for 115200 baud')
    if not args.port:
        from serial.tools import list_ports
        print('\n'.join(f'{item.device}: {item.description}' for item in list_ports.comports()))
        args.port = input('COM port: ').strip()
    # USB-UART bridge, TTL 3.3 V, 115200 8N1. No DTR/RTS control of MCU reset.
    with serial.Serial(args.port, baudrate=args.baud, bytesize=serial.EIGHTBITS,
                       parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                       timeout=0.01, write_timeout=0.1, rtscts=False, dsrdtr=False) as port:
        incoming = bytearray()
        for i in range(args.count):
            seq = (args.seq + i) & 255
            request = encode_ping(seq)
            for attempt in range(3):
                started = time.monotonic()
                if args.split:
                    port.write(request[:3])
                    time.sleep(0.005)
                    port.write(request[3:])
                else:
                    port.write(request)
                deadline = started + 0.1  # Existing ACK timeout: 100 ms.
                success = False
                while time.monotonic() < deadline:
                    incoming.extend(port.read(256))
                    for frame in extract_frames(incoming):
                        if frame[4] != seq:
                            continue
                        if frame[3] == 0x81:
                            raise RuntimeError(f'NACK SEQ={seq}: {frame[6:-2].hex()}; check retained sequence cache')
                        if frame[3] == 0x82 and frame[5] == 0:
                            print(f'PONG SEQ={seq} attempt={attempt+1} RTT={(time.monotonic()-started)*1000:.2f} ms')
                            success = True
                    if success:
                        break
                if success:
                    break
                # Retry the exact same bytes/SEQ. Never reset firmware cache.
            else:
                raise TimeoutError(f'No PONG for SEQ={seq} after three attempts')
        print(f'PASS; next normal SEQ={(args.seq+args.count)&255}. Reconnect with this sequence or retry the last one.')


if __name__ == '__main__':
    main()
