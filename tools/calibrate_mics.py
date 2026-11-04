#!/usr/bin/env python3
"""
Offline-Kalibrierung (Stand Firmware Rev 4.20.0): sucht je Mikrofon die
Entfernungskorrektur DIST<i> (0.001 mm entlang der Linie Mic <->
Scheibenmitte, siehe applyMicGeometry() bzw. mic_geometry.py), die den
Fehler ueber eine Reihe echter Schuesse minimiert - dasselbe Modell wie
CAL START auf dem Geraet, aber mit feinerem Raster, beliebig vielen
Schuessen und optional gegen vermessene Trefferpositionen (--truth).

Nutzung:
    python calibrate_mics.py shots.txt
    python calibrate_mics.py shots.txt --truth truth.txt --mics 4

shots.txt: Konsolen-/TCP-Ausgabe des ESP32 (SHOW-Zeile + "shot"-Zeilen).
Die SHOW-Zeile liefert Mikrofon-Anordnung (mic_layout) und Ersatztemperatur
(temp_set_c); die Schallgeschwindigkeit je Schuss kommt aus sound_act_mps
(z.B. bei SET DHT=1), sofern --temp nicht angegeben ist. Ausgewertet wird je
Mikrofon die erste Flanke aus air_ns (verschachteltes oder flaches Format);
Frontplatten- (front) und TESTSHOOT-Schuesse (synthetic) werden ignoriert.

Modell und Freiheitsgrade:
- Je Mikrofon EINE Korrektur entlang seiner Linie zur Scheibenmitte, die
  Richtung bleibt fest. Ein zusaetzlicher Timing-Offset ist nahe der Mitte
  davon nicht unterscheidbar (1 mm ~ 2,9 us) und wird daher nicht gesucht.
- DIST0 bleibt 0 (Bezug, wie in der Firmware).
- Die Schallgeschwindigkeit wird NICHT gefittet (nur aus der Temperatur).
- Unterschied zur Firmware: ohne --truth wird der Rest-Fehler der besten
  Dreier-Kombination OHNE Kugeldurchmesser-Korrektur (BSHIFTPCT) minimiert.

--mics 4: nur AIR0-AIR3 (Eck-Mikrofone), --mics 6: alle.

--truth FILE (optional): vermessene Trefferpositionen in mm, eine Zeile je
verwertbarem Schuss in chronologischer Reihenfolge (nach "ts"), Format "x,y"
oder "idx: x,y". Dann wird der Abstand zwischen berechneter und echter
Position minimiert statt der internen Konsistenz.

Ausgabe: DIST0..DIST5 und fertige Befehle (SET DIST<i>=... bzw. eine
CAL IMPORT-Zeile).
"""

import argparse
import itertools
import json
import math
import sys
import time

import numpy as np

import mic_geometry


# ---------------------------------------------------------------------------
# Log-Parsing
# ---------------------------------------------------------------------------

def first_edge(v):
    """air_ns-Eintrag eines Mics (Liste, Zahl oder None) -> erste Flanke oder None."""
    if v is None:
        return None
    if isinstance(v, list):
        vals = [x for x in v if x is not None]
        return float(min(vals)) if vals else None
    return float(v)


def parse_log(text):
    cfg, shots = {}, []
    for line in text.splitlines():
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        typ = obj.get("type")
        if typ == "config":
            cfg = mic_geometry.config_values(obj)
        elif typ in ("shot", "calshot"):
            if obj.get("front") or obj.get("synthetic"):
                continue
            air_ns = obj.get("air_ns")
            if air_ns is None or len(air_ns) != mic_geometry.NUM_AIR:
                continue
            edges = [first_edge(v) for v in air_ns]
            shots.append({
                "seq": obj.get("seq", obj.get("idx")),
                "ts": obj.get("ts", 0),
                "t": [e if e is not None else 0.0 for e in edges],
                "seen": [e is not None for e in edges],
                "sound_mps": obj.get("sound_act_mps"),
            })
    return cfg, shots


def parse_truth(text):
    truth = []
    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        if ":" in line:
            line = line.split(":", 1)[1].strip()
        parts = [p for p in line.replace(";", ",").split(",") if p.strip()]
        if len(parts) != 2:
            parts = line.split()
        if len(parts) != 2:
            raise ValueError(f"Kann Truth-Zeile nicht lesen: {line!r}")
        truth.append((float(parts[0]), float(parts[1])))
    return truth


# ---------------------------------------------------------------------------
# Vektorisierte Trilateration wie solveAirPair() (eigenes z je Mic). Jede
# Groesse darf Skalar oder numpy-Array sein - damit wird das Raster EINES
# Mikrofons auf einmal ausgewertet.
# ---------------------------------------------------------------------------

def solve_pair_vec(Xr, Yr, Zr, Xa, Ya, Za, Xb, Yb, Zb, tr, ta, tb, c):
    ra = (ta - tr) * c
    rb = (tb - tr) * c
    Kr = Xr**2 + Yr**2 + Zr**2
    A1 = 2 * (Xa - Xr); B1 = 2 * (Ya - Yr); C1 = 2 * ra
    D1 = (Xa**2 + Ya**2 + Za**2) - Kr - ra**2
    A2 = 2 * (Xb - Xr); B2 = 2 * (Yb - Yr); C2 = 2 * rb
    D2 = (Xb**2 + Yb**2 + Zb**2) - Kr - rb**2

    det = A1 * B2 - A2 * B1
    ok = np.abs(det) > 1e-6
    det_s = np.where(ok, det, 1.0)
    x0 = (D1 * B2 - D2 * B1) / det_s
    x1 = (C2 * B1 - C1 * B2) / det_s
    y0 = (A1 * D2 - A2 * D1) / det_s
    y1 = (A2 * C1 - A1 * C2) / det_s

    px = x0 - Xr
    py = y0 - Yr
    qa = 1.0 - x1**2 - y1**2
    qb = -2.0 * (px * x1 + py * y1)
    qc = -(px**2 + py**2 + Zr**2)

    qa_small = np.abs(qa) < 1e-6
    qa_s = np.where(qa_small, 1.0, qa)
    disc = qb**2 - 4.0 * qa * qc
    sq = np.sqrt(np.clip(disc, 0.0, None))
    d_plus = (-qb + sq) / (2.0 * qa_s)
    d_minus = (-qb - sq) / (2.0 * qa_s)
    pick_plus = (d_plus > 0) & ((d_minus <= 0) | (d_plus < d_minus))
    d_quad = np.where(pick_plus, d_plus, d_minus)
    d_quad_ok = (disc >= 0.0) & ((d_plus > 0) | (d_minus > 0)) & ~qa_small

    qb_small = np.abs(qb) < 1e-6
    d_lin = -qc / np.where(qb_small, 1.0, qb)
    d_lin_ok = qa_small & ~qb_small & (d_lin > 0)

    d = np.where(qa_small, d_lin, d_quad)
    ok = ok & np.where(qa_small, d_lin_ok, d_quad_ok)
    return x0 + x1 * d, y0 + y1 * d, d, ok


def build_trios(shots, mic_idx):
    """Je Schuss alle Dreier-Kombinationen (ref = kleinste Zeit) samt der
    uebrigen Kontroll-Mics - unabhaengig von der Geometrie."""
    out = []
    for shot in shots:
        seen_idx = [i for i in mic_idx if shot["seen"][i]]
        trios = []
        for trio in itertools.combinations(seen_idx, 3):
            ref = min(trio, key=lambda k: shot["t"][k])
            a, b = [k for k in trio if k != ref]
            others = [k for k in seen_idx if k not in (ref, a, b)]
            trios.append((ref, a, b, others))
        out.append(trios)
    return out


def total_cost(shots, trios_per_shot, X, Y, Z, truth=None):
    """Summe ueber alle Schuesse: Rest-Fehler der besten Dreier-Kombination
    (wie solveAirPosition()), mit --truth der Abstand dieser Loesung zur
    echten Position. X/Y/Z: je Mic Skalar oder (G,)-Array."""
    total = 0.0
    for i, (shot, trios) in enumerate(zip(shots, trios_per_shot)):
        t, c = shot["t"], shot["c"]
        best_res = best_x = best_y = None
        for ref, a, b, others in trios:
            x, y, d, ok = solve_pair_vec(X[ref], Y[ref], Z[ref], X[a], Y[a], Z[a],
                                         X[b], Y[b], Z[b], t[ref], t[a], t[b], c)
            res = 0.0
            for m in others:
                dc = np.sqrt((x - X[m])**2 + (y - Y[m])**2 + Z[m]**2)
                res = res + np.abs(dc - (d + (t[m] - t[ref]) * c))
            res = res / len(others) if others else np.zeros_like(x)
            res = np.where(ok, res, 1e6)
            if best_res is None:
                best_res, best_x, best_y = res, x, y
            else:
                take = res < best_res
                best_x = np.where(take, x, best_x)
                best_y = np.where(take, y, best_y)
                best_res = np.where(take, res, best_res)
        if best_res is None:
            total = total + 1e6
        elif truth is not None:
            tx, ty = truth[i]
            err = np.sqrt((best_x - tx)**2 + (best_y - ty)**2)
            total = total + np.where(best_res >= 1e6, 1e6, err)
        else:
            total = total + best_res
    return total


def scaled(nom, dist_um):
    """Position eines Mics (Skalar oder Array von dist_um), wie applyMicGeometry()."""
    x, y, z = nom
    r = math.sqrt(x * x + y * y + z * z)
    f = 1.0 + np.asarray(dist_um, dtype=float) / 1000.0 / r
    return x * f, y * f, z * f


def start_positions(shots, trios, X, Y, Z):
    """Lage je Schuss aus der besten Dreier-Kombination (Startwert)."""
    out = []
    for shot, tr in zip(shots, trios):
        t, c = shot["t"], shot["c"]
        best = None
        for ref, a, b, others in tr:
            x, y, d, ok = solve_pair_vec(X[ref], Y[ref], Z[ref], X[a], Y[a], Z[a],
                                         X[b], Y[b], Z[b], t[ref], t[a], t[b], c)
            if not ok:
                continue
            res = sum(abs(math.sqrt((x - X[m])**2 + (y - Y[m])**2 + Z[m]**2)
                          - (d + (t[m] - t[ref]) * c)) for m in others)
            if best is None or res < best[0]:
                best = (res, float(x), float(y))
        out.append((best[1], best[2]) if best else (0.0, 0.0))
    return out


def joint_fit(shots, mic_idx, layout, truth, iters=30):
    """Gemeinsame Ausgleichsrechnung (Gauss-Newton mit Daempfung): je Schuss
    Lage x/y (bei --truth fest) und Startzeit s0, dazu DIST1..DIST5 (DIST0 =
    Bezug). Residuum je Mic und Schuss: |P - M_i(dist_i)| - (s0 + c*t).
    Glatter als die Suche je Mikrofon, die bei der internen Konsistenz in
    Nebenminima haengen bleibt. Liefert dist in 0.001mm und den RMS-Rest in mm."""
    nom = [np.array(p, dtype=float) for p in mic_geometry.LAYOUTS[layout]]
    unit = [p / np.linalg.norm(p) for p in nom]
    free_d = [i for i in mic_idx if i != 0]
    ns = len(shots)
    fix_xy = truth is not None

    X0, Y0, Z0 = mic_geometry.mic_positions(layout)
    start = truth if fix_xy else start_positions(shots, build_trios(shots, mic_idx), X0, Y0, Z0)

    # Parametervektor: [x_j, y_j]* (ohne truth), s0_j*, dist_k* (mm)
    nxy = 0 if fix_xy else 2 * ns
    par = np.zeros(nxy + ns + len(free_d))
    if not fix_xy:
        par[0:nxy:2] = [p[0] for p in start]
        par[1:nxy:2] = [p[1] for p in start]
    obs = [(j, i) for j, s in enumerate(shots) for i in mic_idx if s["seen"][i]]

    def residuals(pv):
        d = np.zeros(mic_geometry.NUM_AIR)
        d[free_d] = pv[nxy + ns:]
        r = np.empty(len(obs))
        J = np.zeros((len(obs), len(pv)))
        for k, (j, i) in enumerate(obs):
            s = shots[j]
            px, py = (start[j] if fix_xy else (pv[2 * j], pv[2 * j + 1]))
            m = nom[i] + d[i] * unit[i]
            v = np.array([px, py, 0.0]) - m
            D = float(np.linalg.norm(v))
            r[k] = D - (pv[nxy + j] + s["c"] * s["t"][i])
            if not fix_xy:
                J[k, 2 * j] = v[0] / D
                J[k, 2 * j + 1] = v[1] / D
            J[k, nxy + j] = -1.0
            if i in free_d:
                J[k, nxy + ns + free_d.index(i)] = -float(v @ unit[i]) / D
        return r, J

    # s0 je Schuss passend zum Start initialisieren
    r, _ = residuals(par)
    for j in range(ns):
        ks = [k for k, (jj, _) in enumerate(obs) if jj == j]
        par[nxy + j] = np.mean(r[ks])
    lam = 1e-3
    r, J = residuals(par)
    cost = float(r @ r)
    for _ in range(iters):
        A = J.T @ J
        g = J.T @ r
        step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), -g)
        cand = par + step
        rc, Jc = residuals(cand)
        cc = float(rc @ rc)
        if cc < cost:
            par, r, J, cost, lam = cand, rc, Jc, cc, lam * 0.3
            if np.max(np.abs(step)) < 1e-6:
                break
        else:
            lam *= 10.0
    dist = np.zeros(mic_geometry.NUM_AIR)
    dist[free_d] = par[nxy + ns:] * 1000.0
    dist = np.clip(dist, -mic_geometry.DIST_MAX_UM, mic_geometry.DIST_MAX_UM)
    return dist, math.sqrt(cost / len(obs))


def consistency(shots, mic_idx, layout, dist):
    """Rest-Fehler-Summe wie solveAirPosition() (ohne BSHIFT) fuer dist."""
    X, Y, Z = mic_geometry.mic_positions(layout, list(dist))
    return float(total_cost(shots, build_trios(shots, mic_idx), X, Y, Z))


def calibrate(shots, mic_idx, layout, truth, step_um, passes):
    nom = mic_geometry.LAYOUTS[layout]
    n = mic_geometry.NUM_AIR
    dist = np.zeros(n)
    trios = build_trios(shots, mic_idx)
    grid = np.arange(-mic_geometry.DIST_MAX_UM, mic_geometry.DIST_MAX_UM + step_um / 2, step_um)

    def geometry(d):
        X, Y, Z = [None] * n, [None] * n, [None] * n
        for i in range(n):
            X[i], Y[i], Z[i] = scaled(nom[i], d[i])
        return X, Y, Z

    def cost(d):
        X, Y, Z = geometry(d)
        return float(total_cost(shots, trios, X, Y, Z, truth))

    base = cost(dist)
    label = "Positions-Fehler (gegen Messwerte)" if truth is not None else "Rest-Fehler (interne Konsistenz)"
    print(f"Raster je Mikrofon: {len(grid)} Werte ({step_um:.0f} um Schritt, +-{mic_geometry.DIST_MAX_UM} um)")
    print(f"Ausgangslage (alle DIST=0): Summe {label} = {base:.3f} mm ueber {len(shots)} Schuesse")

    t0, prev = time.time(), base
    for p in range(passes):
        for m in mic_idx:
            if m == 0:
                continue                      # DIST0 = Bezug, wie in der Firmware
            X, Y, Z = geometry(dist)
            X[m], Y[m], Z[m] = scaled(nom[m], grid)
            costs = total_cost(shots, trios, X, Y, Z, truth)
            dist[m] = grid[int(np.argmin(costs))]
        cur = cost(dist)
        print(f"Runde {p + 1}/{passes}: Summe {label} = {cur:.3f} mm  "
              f"({time.time() - t0:.1f}s)")
        if abs(prev - cur) < 1e-4:
            print("Konvergiert.")
            break
        prev = cur
    return dist, base, cost(dist), label


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("logfile", nargs="?", help="Datei mit SHOW-/shot-JSON-Zeilen (Default: stdin)")
    p.add_argument("--mics", type=int, choices=[4, 6], default=6,
                   help="4 = nur AIR0-AIR3, 6 = alle Mikrofone (Default 6)")
    p.add_argument("--layout", choices=sorted(mic_geometry.LAYOUTS), default=None,
                   help="Mikrofon-Anordnung (Default: mic_layout aus SHOW, sonst angled)")
    p.add_argument("--temp", type=float, default=None,
                   help="Temperatur in Grad C fuer alle Schuesse (Default: sound_act_mps je "
                        "Schuss, sonst temp_set_c aus SHOW, sonst 20)")
    p.add_argument("--method", choices=["fit", "grid"], default="fit",
                   help="fit = gemeinsame Ausgleichsrechnung (Default), grid = Rastersuche je "
                        "Mikrofon wie CAL START (kann in Nebenminima haengen bleiben)")
    p.add_argument("--step", type=float, default=50.0,
                   help="nur grid: Rasterweite in 0.001mm (Default 50)")
    p.add_argument("--passes", type=int, default=5, help="nur grid: Anzahl Runden (Default 5)")
    p.add_argument("--truth", default=None, help="vermessene Trefferpositionen (siehe oben)")
    args = p.parse_args()

    text = open(args.logfile, encoding="utf-8").read() if args.logfile else sys.stdin.read()
    cfg, shots = parse_log(text)
    if cfg.get("legacy"):
        print("WARNUNG: config vor Firmware Rev 4.20.0 - Offsets/Schallgeschwindigkeit "
              "darin werden ignoriert.")

    layout = args.layout or cfg.get("layout", mic_geometry.DEFAULT_LAYOUT)
    temp_c = args.temp if args.temp is not None else cfg.get("temp_c", mic_geometry.DEFAULT_TEMP_C)
    enabled = cfg.get("mic_enabled", [True] * mic_geometry.NUM_AIR)
    mic_idx = [i for i in (range(4) if args.mics == 4 else range(6)) if enabled[i]]

    for s in shots:
        mps = s["sound_mps"] if (args.temp is None and s["sound_mps"]) else \
            mic_geometry.speed_of_sound_mps(temp_c)
        s["c"] = mps * 1e-6
    usable = sorted((s for s in shots if sum(s["seen"][i] for i in mic_idx) >= 4),
                    key=lambda s: s["ts"])
    print(f"{len(shots)} Schuss-Telegramme, {len(usable)} mit >=4 Mikrofonen "
          f"(ohne Kontroll-Mic kein Rest-Fehler). Anordnung={layout}, Mics={mic_idx}")
    if len(usable) < 3:
        print("Zu wenige verwertbare Schuesse - Abbruch.")
        return
    if len(usable) < 10:
        print(f"WARNUNG: nur {len(usable)} Schuesse - Ergebnis entsprechend unsicher.")

    truth = None
    if args.truth:
        truth = parse_truth(open(args.truth, encoding="utf-8").read())
        if len(truth) != len(usable):
            print(f"FEHLER: {len(truth)} Truth-Zeilen, aber {len(usable)} verwertbare Schuesse - "
                  f"muss exakt uebereinstimmen (chronologische 1:1-Zuordnung). Abbruch.")
            return

    if args.method == "grid":
        dist, base, final, label = calibrate(usable, mic_idx, layout, truth, args.step, args.passes)
        print(f"\n=== Ergebnis (Rastersuche je Mikrofon) ===")
        print(f"Summe {label}: {base:.3f} mm -> {final:.3f} mm "
              f"({(1 - final / base) * 100 if base else 0:.1f}% Verbesserung)")
        print(f"Durchschnitt je Schuss: {base / len(usable):.3f} mm -> {final / len(usable):.3f} mm\n")
    else:
        base = consistency(usable, mic_idx, layout, [0] * mic_geometry.NUM_AIR)
        dist, rms = joint_fit(usable, mic_idx, layout, truth)
        final = consistency(usable, mic_idx, layout, dist)
        print(f"\n=== Ergebnis (gemeinsame Ausgleichsrechnung) ===")
        print(f"RMS-Laufweg-Rest nach dem Fit: {rms * 1000:.1f} um")
        print(f"Rest-Fehler wie Firmware (Mittel je Schuss): {base / len(usable):.3f} mm -> "
              f"{final / len(usable):.3f} mm\n")
        if any(abs(v) >= mic_geometry.DIST_MAX_UM for v in dist):
            print(f"WARNUNG: mindestens ein Wert am Limit +-{mic_geometry.DIST_MAX_UM} um - "
                  f"Anordnung (--layout) bzw. Daten pruefen.\n")
    print("Entfernungskorrektur je Mikrofon (0.001mm, positiv = weiter von der Scheibenmitte):")
    for i in range(mic_geometry.NUM_AIR):
        note = " (Bezug)" if i == 0 else ("" if i in mic_idx else " (nicht ausgewertet)")
        print(f"  AIR{i}: DIST{i}={int(round(dist[i])):6d}{note}")
    print()
    for i in mic_idx:
        print(f"SET DIST{i}={int(round(dist[i]))}")
    print("CAL IMPORT " + ",".join(f"DIST{i}={int(round(dist[i]))}" for i in mic_idx))


if __name__ == "__main__":
    main()
