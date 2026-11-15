#!/usr/bin/env python3
"""
Mikrofon-Geometrie und Schallgeschwindigkeit wie in der Firmware (Rev 4.20.0)
- gemeinsam genutzt von replay_shot.py und calibrate_mics.py.

Spiegelt:
  include/board_layout.h      MIC_LAYOUT (Soll-Positionen x/y/z je Mikrofon)
  applyMicGeometry()          Entfernungskorrektur SET DIST<i> (0.001 mm)
                              entlang der Linie Mic <-> Scheibenmitte
  speedOfSoundMps()           c = 331,3 * sqrt(1 + T/273,15), nur Temperatur

Koordinaten in mm, Ursprung = Scheibenmitte, x nach rechts, y nach oben,
z = Abstand vor der Scheibe. Index = AIR0..AIR5:
  0 links-unten  1 rechts-unten  2 links-oben  3 rechts-oben
  4 links-mitte  5 rechts-mitte

Bei Aenderungen an board_layout.h hier nachziehen.

Nur Standardbibliothek.
"""

import math

NUM_AIR = 6

# Soll-Positionen (x, y, z) je Mikrofon in mm, identisch zu board_layout.h
LAYOUTS = {
    # auf die Scheibenmitte ausgerichtet (Default ab Rev 4.20.0)
    # Messelement (Membran), Vermessung 2026-11-15 - siehe board_layout.h
    "angled": [(-110.54, -75.46, 25.15), (110.54, -75.46, 25.15),
               (-110.54,  75.46, 25.15), (110.54,  75.46, 25.15),
               (-114.33,   0.0,  25.76), (114.33,   0.0,  25.76)],
    # flach in der Seitenwand (bis Rev 4.19, Werks-Defaults MICHALFX/STANDOFFPAPER)
    "flat":   [(-115.0, -85.0, 28.0), (115.0, -85.0, 28.0),
               (-115.0,  85.0, 28.0), (115.0,  85.0, 28.0),
               (-115.0,   0.0, 28.0), (115.0,   0.0, 28.0)],
}
DEFAULT_LAYOUT = "angled"
DEFAULT_TEMP_C = 20.0
DIST_MAX_UM = 10000


def speed_of_sound_mps(temp_c):
    """Wie speedOfSoundMps() der Firmware: trockene Luft, nur Temperatur."""
    return 331.3 * math.sqrt(1.0 + temp_c / 273.15)


def mic_positions(layout=DEFAULT_LAYOUT, dist_um=None):
    """Tatsaechlich gerechnete Positionen (Listen x, y, z) inkl. der
    Entfernungskorrektur dist_um[i] (0.001 mm, positiv = weiter weg) -
    identisch zu applyMicGeometry()."""
    nom = LAYOUTS[layout]
    dist_um = dist_um or [0] * NUM_AIR
    xs, ys, zs = [], [], []
    for (x, y, z), d in zip(nom, dist_um):
        r = math.sqrt(x * x + y * y + z * z)
        f = 1.0 + d / 1000.0 / r if r > 1.0 else 1.0
        xs.append(x * f)
        ys.append(y * f)
        zs.append(z * f)
    return xs, ys, zs


def positions_from_raw(mic_pos_um):
    """mic_pos_um aus dem raw-Telegramm ([[x,y,z],...] in 0.001 mm) -> x, y, z in mm."""
    xs = [p[0] / 1000.0 for p in mic_pos_um]
    ys = [p[1] / 1000.0 for p in mic_pos_um]
    zs = [p[2] / 1000.0 for p in mic_pos_um]
    return xs, ys, zs


def config_values(obj):
    """Relevante Werte aus einem config-Telegramm (SHOW). Liefert ein dict nur
    mit den Feldern, die im Telegramm vorkommen. Telegramme vor Rev 4.20.0
    (mic_offset_ns/sound_mps/standoff_paper_mm) werden erkannt und als
    "legacy" markiert - deren Kalibrierung passt nicht zum neuen Modell."""
    out = {}
    if "mic_layout" in obj:
        out["layout"] = obj["mic_layout"]
    if "mic_dist_um" in obj:
        out["dist_um"] = [int(v) for v in obj["mic_dist_um"]]
    if "temp_set_c" in obj:
        out["temp_c"] = float(obj["temp_set_c"])
    if "mic_enabled" in obj:
        out["mic_enabled"] = [bool(v) for v in obj["mic_enabled"]]
    if "cluster_radius_um" in obj:
        out["cluster_radius_mm"] = obj["cluster_radius_um"] / 1000.0
    if "mic_offset_ns" in obj or "sound_mps" in obj:
        out["legacy"] = True
    return out
