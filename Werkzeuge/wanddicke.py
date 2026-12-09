"""Misst, wie dick/doppelt die Wände sind – aus den Rohdaten (ungeglättet, nicht eingerastet).
Aufruf: python3 wanddicke.py Scans/Rohdaten/<Zeit> Scans/<Scan-UUID> [Posen-Datei, Standard frames.json]
Pro Wand: Streuung aller Punkte um die Wandebene, Versatz zwischen den Bildern und – das beste Drift-Maß – „Drift“:
an derselben Wandstelle (10-cm-Streifen) letztes Drittel der Aufnahme minus erstes Drittel."""
import json, sys, numpy as np

raw, scan = sys.argv[1], sys.argv[2]
frames = json.load(open(f'{raw}/{sys.argv[3] if len(sys.argv) > 3 else "frames.json"}'))
walls = json.load(open(f'{scan}/rooms.json'))[0]['walls']

def points(f, step=2):
    w, h = f['depthWidth'], f['depthHeight']
    d = np.fromfile(f'{raw}/{f["depth"]}', '<f4').reshape(h, w)[::step, ::step]
    ok = (d > 0.2) & (d < 3.5)
    if f['confidence']:
        ok &= np.fromfile(f'{raw}/{f["confidence"]}', 'u1').reshape(h, w)[::step, ::step] >= 2
    j, i = np.nonzero(ok); z = d[ok]
    K = np.array(f['intrinsics']).reshape(3, 3).T
    u = (i * step + 0.5) * f['width'] / w; v = (j * step + 0.5) * f['height'] / h
    cam = np.stack([(u - K[0, 2]) / K[0, 0] * z, -(v - K[1, 2]) / K[1, 1] * z, -z, np.ones_like(z)])  # ARKit: Kamera schaut -z
    return (np.array(f['pose']).reshape(4, 4).T @ cam)[:3].T

with np.errstate(all='ignore'):  # shortcut: numpy+Accelerate auf macOS meldet hier Schein-Überläufe; Ergebnis wird unten auf endlich geprüft
    P = [points(f) for f in frames]
ids = np.concatenate([np.full(len(p), int(f['image'][:4])) for f, p in zip(frames, P)]); P = np.concatenate(P)  # Bild-Nr. (Posen-Dateien können Lücken haben)
last = max(ids)
assert all(np.isfinite(p).all() for p in P)
print(f'{len(frames)} Bilder, {len(P)} Punkte')

for n, wall in enumerate(walls):
    M = np.array(wall['transform']).reshape(4, 4).T; half = np.array(wall['dimensions'][:2]) / 2
    r = P - M[:3, 3]; d = r @ M[:3, 2]
    m = (np.abs(d) < 0.15) & (np.abs(r @ M[:3, 0]) < half[0] - 0.1) & (np.abs(r @ M[:3, 1]) < half[1] - 0.1)
    d, fid, al = d[m], ids[m], (r @ M[:3, 0])[m]
    if len(d) < 1000: continue
    keep = np.abs(d - np.median(d)) < 0.10  # gleiches Fenster wie die alte Messung (±10 cm um die Hauptschicht)
    d, fid, al = d[keep] - np.median(d[keep]), fid[keep], al[keep]
    strip, drift = np.round(al / 0.1), []
    for st in np.unique(strip):
        a, b = d[(strip == st) & (fid < last / 3)], d[(strip == st) & (fid > 2 * last / 3)]
        if len(a) > 200 and len(b) > 200: drift.append(np.median(b) - np.median(a))
    per = [np.median(d[fid == k]) for k in np.unique(fid) if (fid == k).sum() > 300]
    if len(per) < 3: continue
    h, e = np.histogram(d, np.arange(-0.06, 0.0601, 0.003)); hs = np.convolve(h, [1, 2, 1], 'same')
    peaks = [round(1000 * (e[i] + 0.0015)) for i in range(1, len(hs) - 1) if hs[i] >= hs[i-1] and hs[i] > hs[i+1] and hs[i] > 0.3 * hs.max()]
    print(f'Wand {n} ({wall["dimensions"][0]:.1f} m): Streuung {1000*d.std():.1f} mm, 95 % innerhalb ±{1000*np.quantile(abs(d), .95):.0f} mm, '
          f'Spitzen {peaks} mm, Versatz zwischen {len(per)} Bildern: σ {1000*np.std(per):.1f} mm, Spanne {1000*(np.quantile(per, .95) - np.quantile(per, .05)):.0f} mm'
          + (f', Drift {1000*np.median(drift):+.0f} mm ({len(drift)} Stellen)' if drift else ''))
