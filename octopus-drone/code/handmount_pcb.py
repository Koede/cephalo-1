"""Fab files (Gerber RS-274X + Excellon) for the two round boards of the modular hand connector.
  pin board  (arm side, dia 21 x 1.6 mm): 5 Mill-Max 0906-2 spring pins, 5 wire holes
  pad board  (hand side, dia 14 x 1.6 mm, ENIG): centre dot + 4 concentric rings on top, wire pads underneath
Dimensions come from handmount.P; x, y are the connector frame seen from the arm side (+z looking down).
Top copper of the pad board faces the pins. Top copper of the pin board faces the arm; the pins hang from its bottom.
  python3 handmount_pcb.py   -> handmount_pcb/<board>/*.gbr, *.drl, handmount_pcb.json, handmount_pcb.zip
"""
import json
import os
import zipfile
import numpy as np
import handmount as H

P = H.P
NETS = P["pin_names"]                      # centre -> out: DATA, ID, AUX, GND, 12V
POWER = ("GND", "12V")


def pol(r, a):
    return (r * np.cos(np.radians(a)), r * np.sin(np.radians(a)))


class Board:
    def __init__(self, name, radius):
        self.name, self.radius = name, radius
        self.cu = {"F": [], "B": []}        # (kind, net, data...) kind: dot(x,y,d) | seg(x0,y0,x1,y1,w) | ring(r,w)
        self.mask = {"F": [], "B": []}
        self.holes = []                     # (x, y, d, net)

    def dot(self, side, net, xy, d, mask=None):
        self.cu[side].append(("dot", net, xy[0], xy[1], d))
        if mask:
            self.mask[side].append(("dot", net, xy[0], xy[1], d + mask))

    def seg(self, side, net, a, b, w):
        self.cu[side].append(("seg", net, a[0], a[1], b[0], b[1], w))

    def ring(self, side, net, r, w, mask=None):
        self.cu[side].append(("ring", net, r, w))
        if mask:
            self.mask[side].append(("ring", net, r, w + mask))

    def hole(self, net, xy, d, pad, mask=None):
        self.holes.append((xy[0], xy[1], d, net))
        for s in "FB":
            self.dot(s, net, xy, pad, mask)

    # ---- output
    def _gerber(self, items, function):
        aps, body = {}, []

        def ap(d):
            if d not in aps:
                aps[d] = 10 + len(aps)
            return aps[d]

        def c(v):
            return str(int(round(v * 1e6)))
        for it in items:
            if it[0] == "dot":
                body.append(f"D{ap(round(it[4], 4))}*\nX{c(it[2])}Y{c(it[3])}D03*")
            elif it[0] == "seg":
                body.append(f"D{ap(round(it[6], 4))}*\nG01*\nX{c(it[2])}Y{c(it[3])}D02*\nX{c(it[4])}Y{c(it[5])}D01*")
            elif it[0] == "ring":
                r = it[2]
                body.append(f"D{ap(round(it[3], 4))}*\nX{c(r)}Y0D02*\nG75*\nG03*\nX{c(r)}Y0I{c(-r)}J0D01*\nG01*")
        head = ["%TF.GenerationSoftware,Cephalo-1,handmount_pcb.py,1*%", f"%TF.FileFunction,{function}*%", "%FSLAX46Y46*%", "%MOMM*%", "%LPD*%"]
        head += [f"%ADD{n}C,{d:.4f}*%" for d, n in aps.items()]
        return "\n".join(head + body + ["M02*"]) + "\n"

    def write(self, root="handmount_pcb"):
        d = f"{root}/{self.name}"
        os.makedirs(d, exist_ok=True)
        n = self.name
        files = {
            f"{n}-F_Cu.gbr": self._gerber(self.cu["F"], "Copper,L1,Top"),
            f"{n}-B_Cu.gbr": self._gerber(self.cu["B"], "Copper,L2,Bot"),
            f"{n}-F_Mask.gbr": self._gerber(self.mask["F"], "Soldermask,Top"),
            f"{n}-B_Mask.gbr": self._gerber(self.mask["B"], "Soldermask,Bot"),
            f"{n}-Edge_Cuts.gbr": self._gerber([("ring", "", self.radius, 0.05)], "Profile,NP"),
        }
        tools = sorted({h[2] for h in self.holes})
        drl = ["M48", "; DRILL file, plated through holes", "FMAT,2", "METRIC,TZ"] + [f"T{i + 1}C{t:.3f}" for i, t in enumerate(tools)] + ["%", "G90", "G05"]
        for i, t in enumerate(tools):
            drl.append(f"T{i + 1}")
            drl += [f"X{h[0]:.4f}Y{h[1]:.4f}" for h in self.holes if h[2] == t]
        files[f"{n}-PTH.drl"] = "\n".join(drl + ["T0", "M30"]) + "\n"
        for f, s in files.items():
            open(f"{d}/{f}", "w").write(s)
        return d

    # ---- checks
    def _samples(self, it):
        if it[0] == "dot":
            return np.array([[it[2], it[3]]]), it[4] / 2
        if it[0] == "seg":
            a, b = np.array(it[2:4]), np.array(it[4:6])
            n = max(2, int(np.linalg.norm(b - a) / 0.02) + 1)
            return a + (b - a) * np.linspace(0, 1, n)[:, None], it[6] / 2
        t = np.linspace(0, 2 * np.pi, int(2 * np.pi * it[2] / 0.02) + 8)
        return np.stack([it[2] * np.cos(t), it[2] * np.sin(t)], 1), it[3] / 2

    def check(self):
        out = {}
        for s in "FB":
            best = (9.0, "", "")
            its = self.cu[s]
            sm = [self._samples(i) for i in its]
            for i in range(len(its)):
                for j in range(i):
                    if its[i][1] == its[j][1]:
                        continue
                    (A, ra), (B, rb) = sm[i], sm[j]
                    dmin = np.sqrt(((A[:, None, :] - B[None, :, :]) ** 2).sum(-1)).min() - ra - rb
                    if dmin < best[0]:
                        best = (float(dmin), its[i][1], its[j][1])
            out[f"{s}_min_copper_gap"] = [round(best[0], 3), best[1], best[2]]
            edge = min(self.radius - (np.linalg.norm(A, axis=1).max() + r) for A, r in sm)
            out[f"{s}_copper_to_edge"] = round(float(edge), 3)
        ann = []
        for x, y, d, net in self.holes:
            pads = [i[4] for i in self.cu["F"] if i[0] == "dot" and abs(i[2] - x) < 1e-6 and abs(i[3] - y) < 1e-6]
            rings = [i for i in self.cu["F"] if i[0] == "ring" and abs(i[2] - np.hypot(x, y)) < 1e-6]
            w = max(pads) if pads else (rings[0][3] if rings else 2 * (P["dot_r"] - np.hypot(x, y)))
            ann.append(((w - d) / 2))
        out["min_annular_ring"] = round(float(min(ann)), 3)
        hp = np.array([[h[0], h[1]] for h in self.holes]); hd = np.array([h[2] for h in self.holes])
        hh = min(np.linalg.norm(hp[i] - hp[j]) - hd[i] / 2 - hd[j] / 2 for i in range(len(hp)) for j in range(i))
        out["min_hole_to_hole"] = round(float(hh), 3)
        out["holes"] = {f"{t:.2f}": int((hd == t).sum()) for t in sorted(set(hd.tolist()))}
        return out


def pad_board():
    b = Board("pad_board", P["r_pad"])
    b.dot("F", "DATA", (0, 0), 2 * P["dot_r"], mask=0.1)
    for net, r in zip(NETS[1:], P["pin_r"][1:]):
        b.ring("F", net, r, P["ring_w"], mask=0.1)
    # vias sit outside the arc each pin sweeps on its ring (pin azimuth .. +60 deg in the hand frame)
    via = {"DATA": [(0.8, 216)], "ID": [(P["pin_r"][1], 180)], "AUX": [(P["pin_r"][2], 300)],
           "GND": [(P["pin_r"][3], 100), (P["pin_r"][3], 125)], "12V": [(P["pin_r"][4], 350), (P["pin_r"][4], 10)]}
    wire = {"DATA": 216, "ID": 144, "AUX": 288, "GND": 72, "12V": 0}
    for net in NETS:
        pw = net in POWER
        wp = pol(2.6, wire[net])
        b.dot("B", net, wp, 1.6, mask=0.1)
        for r, a in via[net]:
            v = pol(r, a)
            b.holes.append((v[0], v[1], 0.4 if pw else 0.3, net))
            b.dot("B", net, v, 0.8 if pw else 0.6)
            if net == "DATA":
                pass                                             # the centre dot is the via's top pad
            b.seg("B", net, v, wp, 0.8 if pw else 0.3)
    b.sweeps = {n: (a, a + P["twist"]) for n, a in zip(NETS, P["pin_az"])}
    b.vias = via
    return b


def pin_board():
    b = Board("pin_board", P["r_pinboard"])
    for net, r, a in zip(NETS, P["pin_r"], P["pin_az"]):
        pw = net in POWER
        p = pol(r, a)
        w = pol(P["wire_r"], P["wire_az"][net])
        b.hole(net, p, 0.55, 1.5, mask=0.1)
        b.hole(net, w, 1.0, 1.9, mask=0.1)
        b.seg("F", net, p, w, 1.0 if pw else 0.3)
    return b


if __name__ == "__main__":
    res = {}
    for b in (pad_board(), pin_board()):
        d = b.write()
        res[b.name] = b.check()
        print(b.name, res[b.name])
    pb = pad_board()
    ok = True
    for net, vs in pb.vias.items():
        a0, a1 = pb.sweeps[net]
        for r, a in vs:
            if net != "DATA" and ((a - a0) % 360) <= (a1 - a0) + 12:
                ok = False
    res["pad_board"]["vias_clear_of_pin_tracks"] = ok
    res["pad_board"]["centre_via_edge_from_centre"] = round(0.8 - 0.15, 2)
    json.dump(res, open("handmount_pcb.json", "w"), indent=1)
    with zipfile.ZipFile("handmount_pcb.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for root, _, fs in os.walk("handmount_pcb"):
            for f in sorted(fs):
                z.write(os.path.join(root, f))
    print("vias clear of pin tracks:", ok)
