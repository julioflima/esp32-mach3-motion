#!/usr/bin/env python3
"""
esp32_test.py - testa o ESP32 sem o Mach3.

Uso:
    pip install pyserial
    python tools/esp32_test.py COM5 --steps 3200 -1600          # motor 1 +3200, motor 2 -1600
    python tools/esp32_test.py COM5 --steps 3200 0 800 --speed 4000 --accel 20000
    python tools/esp32_test.py AUTO --steps 1000 1000           # procura o ESP32 nas portas COM

Faz o mesmo que o plugin: HELLO -> CONFIG -> SETPOS 0 -> ENABLE -> fatias de 4 ms
com rampa trapezoidal -> espera terminar -> mostra a posicao final -> desabilita.
"""
import argparse
import struct
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("Instale o pyserial:  pip install pyserial")

SYNC = 0xA5
MOVE, STATUS, ESTOP, ENABLE, CONFIG, SETPOS, HELLO = 1, 2, 3, 4, 5, 6, 7
STATUS_REPLY = 0x82
SLICE_US = 4000
MAX_PAYLOAD = 200
DEVICE_RING = 1024
FLAGS = {0x01: "ESTOP", 0x02: "ENABLED", 0x04: "MOVING", 0x08: "CRC_ERR",
         0x10: "OVERFLOW", 0x20: "WATCHDOG", 0x40: "SEQ_ERR"}


def crc8(data, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frame(t, payload=b""):
    body = bytes([t, len(payload)]) + payload
    return bytes([SYNC]) + body + bytes([crc8(body)])


class Parser:
    def __init__(self):
        self.win = bytearray()

    def feed(self, data):
        self.win += data
        out = []
        while True:
            i = self.win.find(bytes([SYNC]))
            if i < 0:
                self.win.clear()
                break
            del self.win[:i]
            if len(self.win) < 3:
                break
            ln = self.win[2]
            if ln > MAX_PAYLOAD:
                del self.win[:1]
                continue
            if len(self.win) < ln + 4:
                break
            if crc8(self.win[1:3 + ln]) != self.win[3 + ln]:
                del self.win[:1]
                continue
            out.append((self.win[1], bytes(self.win[3:3 + ln])))
            del self.win[:ln + 4]
        return out


def parse_status(p):
    free, seq, flags, under, axes = struct.unpack_from("<HBBHB", p, 0)
    pos = list(struct.unpack_from("<%di" % axes, p, 7))
    return dict(free=free, seq=seq, flags=flags, underruns=under, axes=axes, pos=pos)


def flag_names(f):
    return ",".join(n for b, n in FLAGS.items() if f & b) or "-"


class Esp:
    def __init__(self, port, baud):
        self.s = serial.Serial(port, baud, timeout=0.02, dsrdtr=False, rtscts=False)
        self.s.dtr = False
        self.s.rts = False
        self.p = Parser()
        self.st = None
        self.seq = 0

    def send(self, t, payload=b""):
        self.s.write(frame(t, payload))

    def poll(self, wait=0.0):
        end = time.time() + wait
        while True:
            for t, pl in self.p.feed(self.s.read(512)):
                if t == STATUS_REPLY:
                    self.st = parse_status(pl)
            if time.time() >= end:
                return self.st

    def hello(self, timeout=1.5):
        end = time.time() + timeout
        while time.time() < end:
            self.send(HELLO)
            if self.poll(0.2):
                return self.st
        return None


def find_port(baud):
    for p in serial.tools.list_ports.comports():
        try:
            e = Esp(p.device, baud)
            ok = e.hello(1.2)
            e.s.close()
            if ok:
                return p.device
        except (serial.SerialException, OSError):
            pass
    return None


def trapezoid(steps, vmax, acc, dt):
    """Lista de passos inteiros por fatia, perfil trapezoidal, soma exata = steps."""
    n = abs(steps)
    if n == 0:
        return []
    sign = 1 if steps > 0 else -1
    out, done, v, frac = [], 0, 0.0, 0.0
    while done < n:
        remaining = n - done
        if v * v / (2 * acc) >= remaining:   # hora de frear
            v = max(v - acc * dt, acc * dt)
        else:
            v = min(v + acc * dt, vmax)
        frac += v * dt
        k = min(int(frac), remaining)
        frac -= k
        out.append(k * sign)
        done += k
    return out


def main():
    ap = argparse.ArgumentParser(description="Teste do ESP32 Motion sem o Mach3")
    ap.add_argument("port", help="porta COM (ex.: COM5, /dev/ttyUSB0) ou AUTO")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--steps", type=int, nargs="+", default=[3200, 3200], help="passos por motor")
    ap.add_argument("--speed", type=float, default=3200, help="passos/s (max ~45000)")
    ap.add_argument("--accel", type=float, default=16000, help="passos/s^2")
    ap.add_argument("--step-inv", type=int, default=0, help="mascara de inversao de STEP")
    ap.add_argument("--dir-inv", type=int, default=0, help="mascara de inversao de DIR")
    ap.add_argument("--en-inv", type=int, default=1, help="1 = ENABLE ativo em nivel baixo")
    a = ap.parse_args()

    port = a.port
    if port.upper() == "AUTO":
        print("Procurando o ESP32...")
        port = find_port(a.baud)
        if not port:
            sys.exit("ESP32 nao encontrado em nenhuma porta COM.")
    esp = Esp(port, a.baud)
    st = esp.hello()
    if not st:
        sys.exit(f"Sem resposta do ESP32 em {port}.")
    axes = st["axes"]
    print(f"ESP32 em {port}: {axes} motor(es), flags={flag_names(st['flags'])}")

    steps = (a.steps + [0] * axes)[:axes]
    esp.send(ESTOP)
    esp.send(CONFIG, struct.pack("<BBBH", a.step_inv, a.dir_inv, a.en_inv, SLICE_US))
    esp.send(SETPOS, struct.pack("<B%di" % axes, axes, *([0] * axes)))
    esp.send(ENABLE, b"\x01")
    esp.poll(0.1)

    dt = SLICE_US / 1e6
    profiles = [trapezoid(s, a.speed, a.accel, dt) for s in steps]
    nslices = max((len(p) for p in profiles), default=0)
    slices = [[p[i] if i < len(p) else 0 for p in profiles] for i in range(nslices)]
    per_pkt = (MAX_PAYLOAD - 3) // (2 * axes)
    print(f"Enviando {nslices} fatias ({nslices * dt:.2f} s): {steps}")

    i, in_flight, t0 = 0, 0, time.time()
    while i < len(slices):
        st = esp.poll(0.005)
        if st["flags"] & 0x01:
            sys.exit(f"ESP32 entrou em E-stop ({flag_names(st['flags'])})")
        if st["seq"] == esp.seq:
            in_flight = 0
        credit = st["free"] - in_flight
        n = min(per_pkt, credit, len(slices) - i)
        if n > 0:
            esp.seq = (esp.seq + 1) & 0xFF
            body = struct.pack("<BBB", esp.seq, n, axes)
            for sl in slices[i:i + n]:
                body += struct.pack("<%dh" % axes, *sl)
            esp.send(MOVE, body)
            i += n
            in_flight += n
        else:
            esp.send(STATUS)

    while True:                       # espera terminar (o STATUS também alimenta o watchdog)
        esp.send(STATUS)
        st = esp.poll(0.02)
        if not st["flags"] & 0x04:
            break
    print(f"Terminou em {time.time() - t0:.2f} s. Posicao: {st['pos']}  "
          f"(esperado {steps})  underruns={st['underruns']}  flags={flag_names(st['flags'])}")
    print("OK" if st["pos"] == steps else "ATENCAO: posicao diferente do esperado")
    esp.send(ENABLE, b"\x00")
    esp.s.close()


if __name__ == "__main__":
    main()
