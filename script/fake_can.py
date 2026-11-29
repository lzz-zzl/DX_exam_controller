import socket, struct, time

s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
s.bind(('can0',))
while True:
    for mid in [0x201, 0x202, 0x203, 0x204]:
        s.send(struct.pack('<IB3x8s', mid, 8, struct.pack('>HHHBB', 0, 0, 0, 40, 0)))
    time.sleep(0.001)
