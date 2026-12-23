"""Carries protocol.Msg between robots over Wi-Fi (UDP broadcast). On the ESP32s the same bytes go over ESP-NOW.

python3 lock/link.py        self-check on this machine
"""

import socket
import protocol as P


class Link:
    def __init__(self, key, port=47800, to="255.255.255.255"):
        self.key, self.to = key, (to, port)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        self.s.bind(("", port))
        self.s.setblocking(False)

    def send(self, msg):
        try:
            self.s.sendto(msg.pack(self.key), self.to)
        except OSError:
            pass  # network down = a lost message; the protocol already copes with those

    def receive(self):
        """All valid messages waiting, oldest first."""
        out = []
        while True:
            try:
                m = P.Msg.unpack(self.s.recvfrom(256)[0], self.key)
            except BlockingIOError:
                return out
            if m:
                out.append(m)


if __name__ == "__main__":
    import time

    a, b = Link(b"k" * 16, 47801, "127.0.0.1"), Link(b"other key", 47801, "127.0.0.1")
    a.to, b.to = ("127.0.0.1", 47802), ("127.0.0.1", 47802)
    c = Link(b"k" * 16, 47802)
    got = []
    for i in range(100):
        a.send(P.Msg(1, P.TONGUE, P.PAIR, False, 0, i + 1, 90))
        b.send(P.Msg(3, P.SOCKET, P.PAIR, False, 0, i + 1, 90))
        a.s.sendto(b"noise", ("127.0.0.1", 47802))
        time.sleep(0.002)
        got += c.receive()
    time.sleep(0.1)
    got += c.receive()
    assert [m.seq for m in got] == list(range(1, 101)) and all(m.id == 1 for m in got)
    print("100 of 100 messages arrived; a stranger's messages and noise were dropped")
