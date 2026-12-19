#!/usr/bin/env python3
"""
Gate simulator + operator panel for the OpenPLC gate project.
Standard library only (Python 3.8+, tkinter for the panel).

It plays the role of the field: limit switches, photocell, push buttons, the
motor and the gate. It is a Modbus TCP SLAVE on port 5021; OpenPLC Runtime
polls it as a "slave device".

Modbus map (all addresses start at 0):
  Discrete inputs  (PLC %IX100.0..%IX100.5, 6 points)
     0 PB_CMD  1 ES_01 (NC)  2 PH_01 (NC, TRUE = beam clear)
     3 LS_OPEN 4 LS_CLOSED   5 PB_RESET
  Coils            (PLC %QX100.0..%QX100.3, 4 points)
     0 KM_OPEN  1 KM_CLOSE  2 HL_WARN  3 HL_FLT
  Holding registers written by PLC (PLC %QW100..%QW101, 2 registers)
     0 state  1 fault code

Run:   python gate_sim.py            (panel + Modbus server)
       python gate_sim.py --headless (no window, for tests)
"""
import socket
import struct
import sys
import threading
import time

PORT = 5021
DT = 0.02          # s, plant time step (same as the PLC scan)
SPEED = 10.0       # % of travel per second (10 s for a full stroke)

STATES = {0: "CLOSED", 1: "OPENING", 2: "OPEN", 3: "CLOSING", 4: "STOPPED", 9: "FAULT"}
FAULTS = {0: "-", 1: "E-stop", 2: "Both limit switches ON (sensor fault)",
          3: "Travel timeout (limit not reached in 15 s)", 4: "Power-up: press RESET"}


class Plant:
    def __init__(self):
        self.lock = threading.Lock()
        self.di = [False] * 8
        self.coils = [False] * 8
        self.ir = [0] * 4
        self.hr = [0] * 8
        self.pos = 0.0                  # 0 = closed, 100 = open (leaf fully raised)
        self.estop = False              # True = pressed
        self.btn = {"cmd": False, "reset": False}
        self.inj = {"obstacle": False, "ls_open_dead": False,
                    "ls_closed_dead": False, "motor_dead": False}

    def step(self):
        with self.lock:
            i, c = self.inj, self.coils
            if not i["motor_dead"]:
                if c[0] and not c[1]:
                    self.pos = min(100.0, self.pos + SPEED * DT)
                elif c[1] and not c[0]:
                    self.pos = max(0.0, self.pos - SPEED * DT)
            d = self.di
            d[0] = self.btn["cmd"]
            d[1] = not self.estop                          # NC contact
            d[2] = not i["obstacle"]                       # NC photocell
            d[3] = False if i["ls_open_dead"] else self.pos >= 99.5
            d[4] = False if i["ls_closed_dead"] else self.pos <= 0.5
            d[5] = self.btn["reset"]


# ------------------------------------------------------- Modbus TCP slave ---
class ModbusServer(threading.Thread):
    def __init__(self, plant, port=PORT):
        super().__init__(daemon=True)
        self.p = plant
        self.port = port
        self.sock = socket.socket()
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.listen(5)

    def run(self):
        while True:
            conn, _ = self.sock.accept()
            threading.Thread(target=self.client, args=(conn,), daemon=True).start()

    @staticmethod
    def recv_all(conn, n):
        buf = b""
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                raise ConnectionError
            buf += chunk
        return buf

    def client(self, conn):
        try:
            while True:
                hdr = self.recv_all(conn, 7)
                tid, pid, ln, uid = struct.unpack(">HHHB", hdr)
                pdu = self.recv_all(conn, ln - 1)
                resp = self.handle(pdu)
                conn.sendall(struct.pack(">HHHB", tid, pid, len(resp) + 1, uid) + resp)
        except (ConnectionError, OSError):
            pass
        finally:
            conn.close()

    def handle(self, pdu):
        fc = pdu[0]
        p = self.p
        try:
            with p.lock:
                if fc in (1, 2):
                    addr, qty = struct.unpack(">HH", pdu[1:5])
                    src = p.coils if fc == 1 else p.di
                    if addr + qty > len(src):
                        return bytes([fc | 0x80, 2])
                    nbytes = (qty + 7) // 8
                    out = bytearray(nbytes)
                    for k in range(qty):
                        if src[addr + k]:
                            out[k // 8] |= 1 << (k % 8)
                    return bytes([fc, nbytes]) + bytes(out)
                if fc in (3, 4):
                    addr, qty = struct.unpack(">HH", pdu[1:5])
                    src = p.hr if fc == 3 else p.ir
                    if addr + qty > len(src):
                        return bytes([fc | 0x80, 2])
                    return bytes([fc, qty * 2]) + b"".join(
                        struct.pack(">H", src[addr + k] & 0xFFFF) for k in range(qty))
                if fc == 5:
                    addr, val = struct.unpack(">HH", pdu[1:5])
                    p.coils[addr] = val == 0xFF00
                    return pdu[:5]
                if fc == 6:
                    addr, val = struct.unpack(">HH", pdu[1:5])
                    p.hr[addr] = val
                    return pdu[:5]
                if fc == 15:
                    addr, qty, _ = struct.unpack(">HHB", pdu[1:6])
                    data = pdu[6:]
                    for k in range(qty):
                        p.coils[addr + k] = bool(data[k // 8] >> (k % 8) & 1)
                    return bytes([fc]) + pdu[1:5]
                if fc == 16:
                    addr, qty, _ = struct.unpack(">HHB", pdu[1:6])
                    for k in range(qty):
                        p.hr[addr + k] = struct.unpack(">H", pdu[6 + 2 * k:8 + 2 * k])[0]
                    return bytes([fc]) + pdu[1:5]
        except (IndexError, struct.error):
            return bytes([fc | 0x80, 3])
        return bytes([fc | 0x80, 1])


# --------------------------------------------------------------- panel ---
def run_gui(plant):
    import tkinter as tk

    root = tk.Tk()
    root.title("Gate simulator - field panel (Modbus slave on port %d)" % PORT)
    root.configure(bg="#1e1e1e")
    CW, CH = 440, 300
    cv = tk.Canvas(root, width=CW, height=CH, bg="#1e1e1e", highlightthickness=0)
    cv.grid(row=0, column=0, rowspan=3, padx=8, pady=8)

    left = tk.Frame(root, bg="#1e1e1e")
    left.grid(row=0, column=1, sticky="n", padx=8, pady=8)

    def momentary(parent, text, key, color):
        b = tk.Button(parent, text=text, width=14, bg=color, fg="white", activebackground="#555")
        b.bind("<ButtonPress-1>", lambda e: plant.btn.__setitem__(key, True))
        b.bind("<ButtonRelease-1>", lambda e: plant.btn.__setitem__(key, False))
        return b

    tk.Label(left, text="OPERATOR", fg="#aaa", bg="#1e1e1e").pack(anchor="w")
    momentary(left, "OPEN / CLOSE / STOP", "cmd", "#1f6f3a").pack(pady=2)
    momentary(left, "RESET", "reset", "#7a6a20").pack(pady=2)
    estop = tk.BooleanVar(value=False)
    tk.Checkbutton(left, text="E-STOP pressed", variable=estop, fg="#ff6666", bg="#1e1e1e",
                   selectcolor="#333", activebackground="#1e1e1e",
                   command=lambda: setattr(plant, "estop", estop.get())).pack(anchor="w", pady=4)
    tk.Label(left, text="FAULT INJECTION", fg="#aaa", bg="#1e1e1e").pack(anchor="w", pady=(8, 0))
    labels = {"obstacle": "Obstacle in photocell beam", "ls_open_dead": "Open limit switch failed",
              "ls_closed_dead": "Closed limit switch failed", "motor_dead": "Motor does not move"}
    vars_ = {}
    for k, txt in labels.items():
        vars_[k] = tk.BooleanVar(value=False)
        tk.Checkbutton(left, text=txt, variable=vars_[k], fg="#ffcc66", bg="#1e1e1e",
                       selectcolor="#333", activebackground="#1e1e1e",
                       command=lambda k=k: plant.inj.__setitem__(k, vars_[k].get())).pack(anchor="w")

    status = tk.Label(root, text="", justify="left", fg="white", bg="#1e1e1e", font=("Consolas", 11))
    status.grid(row=1, column=1, sticky="w", padx=8)

    def lamp(x, y, on, color, label):
        cv.create_oval(x, y, x + 16, y + 16, fill=color if on else "#333", outline="#666")
        cv.create_text(x + 22, y + 8, text=label, anchor="w", fill="#ccc", font=("Arial", 9))

    def draw():
        with plant.lock:
            pos, d, c, hr, obs = plant.pos, list(plant.di), list(plant.coils), list(plant.hr), plant.inj["obstacle"]
        cv.delete("all")
        gx0, gx1, gy, gh = 40, 340, 110, 90       # opening between the posts
        cv.create_rectangle(10, gy - 10, gx0, gy + gh + 10, fill="#555", outline="")            # left post
        cv.create_rectangle(gx1, gy - 10, gx1 + 30, gy + gh + 10, fill="#555", outline="")      # right post
        cv.create_line(gx0, gy + gh + 10, gx1, gy + gh + 10, fill="#888")                       # rail
        # roller door: the leaf rises into the box when the gate opens
        top = gy - 10 - 0 
        h_leaf = gh * (1.0 - pos / 100.0)
        if h_leaf > 0.5:
            cv.create_rectangle(gx0, gy, gx1, gy + h_leaf, fill="#6a8caf", outline="#9ab")
            for k in range(1, int(h_leaf // 15) + 1):
                cv.create_line(gx0, gy + k * 15, gx1, gy + k * 15, fill="#40607f")
        cv.create_rectangle(gx0, gy - 14, gx1, gy, fill="#444", outline="#666")   # door box
        cv.create_text(gx0 + 150, gy - 30, text="gate position %.0f %%" % pos, fill="white")
        # photocell
        by = gy + gh + 35
        cv.create_rectangle(gx0 - 25, by - 8, gx0 - 10, by + 8, fill="#cc8833", outline="")
        cv.create_rectangle(gx1 + 5, by - 8, gx1 + 20, by + 8, fill="#cc8833", outline="")
        cv.create_line(gx0 - 10, by, gx1 + 5, by, fill="#ff4444" if obs else "#44dd66", dash=(4, 2), width=2)
        cv.create_text(gx0 + 150, by + 20, text="photocell beam %s" % ("BLOCKED" if obs else "clear"),
                       fill="#ff6666" if obs else "#88dd99", font=("Arial", 9))
        if obs:
            cv.create_rectangle(gx0 + 120, by - 14, gx0 + 190, by + 10, fill="#aa4444", outline="")
            cv.create_text(gx0 + 155, by - 2, text="OBSTACLE", fill="white", font=("Arial", 8, "bold"))
        # lamps and limit switches
        lamp(10, 10, c[2], "#ffaa33", "WARN")
        lamp(90, 10, c[3], "#ff4444", "FAULT")
        lamp(180, 10, d[3], "#33cc66", "LS_OPEN")
        lamp(290, 10, d[4], "#33cc66", "LS_CLOSED")
        lamp(10, 36, c[0], "#33cc66", "KM_OPEN")
        lamp(110, 36, c[1], "#33cc66", "KM_CLOSE")
        status.config(text="State : %s\nFault : %s" % (STATES.get(hr[0], hr[0]), FAULTS.get(hr[1], hr[1])))

    def tick():
        for _ in range(2):
            plant.step()
        draw()
        root.after(40, tick)

    tick()
    root.mainloop()


def main():
    plant = Plant()
    srv = ModbusServer(plant)
    srv.start()
    print("Modbus TCP slave listening on port %d" % PORT)
    if "--headless" in sys.argv:
        n = 0
        while True:
            plant.step()
            n += 1
            time.sleep(DT)
            if n % 100 == 0:
                print("gate position %.1f %%" % plant.pos, flush=True)
    else:
        run_gui(plant)


if __name__ == "__main__":
    main()
