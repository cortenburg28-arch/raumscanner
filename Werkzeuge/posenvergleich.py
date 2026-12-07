"""Vergleicht ARKit-Kameraposen (frames.json) mit den von PhotogrammetrySession berechneten (<modell>.posen.json).
Aufruf: python3 posenvergleich.py <Rohdaten-Ordner> <modell.posen.json>
Legt beide Wege bestmöglich übereinander (Drehung + Verschiebung + Maßstab, Umeyama) und zeigt, wie weit sie danach
auseinanderliegen – große Abweichungen in der zweiten Runde = ARKit-Drift. Schreibt die Ausrichtung (Apple → ARKit-Welt)
als 16 Zahlen spaltenweise nach <modell>.ausrichtung.json, für den Render-Vergleich."""
import json, sys, numpy as np

frames = json.load(open(f'{sys.argv[1]}/frames.json'))
apple = {int(k): np.array(v).reshape(4, 4).T for k, v in json.load(open(sys.argv[2])).items()}
ids = sorted(apple)
A = np.array([apple[i][:3, 3] for i in ids])                                         # Apple
B = np.array([np.array(frames[i]['pose']).reshape(4, 4).T[:3, 3] for i in ids])     # ARKit

ma, mb = A.mean(0), B.mean(0)
U, S, Vt = np.linalg.svd((B - mb).T @ (A - ma))
D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
R = U @ D @ Vt
s = np.trace(np.diag(S) @ D) / ((A - ma) ** 2).sum()
t = mb - s * R @ ma
err = np.linalg.norm((s * (R @ A.T)).T + t - B, axis=1)

print(f'{len(ids)} von {len(frames)} Bildern von Apple eingeordnet, Maßstab Apple→ARKit {s:.4f}')
print(f'Abweichung Kameraort: Median {1000*np.median(err):.0f} mm, 95 % {1000*np.quantile(err, .95):.0f} mm, max {1000*err.max():.0f} mm')
for a, b in ((0, 40), (40, 80), (80, len(frames))):
    m = [(i >= a) & (i < b) for i in ids]
    if any(m): print(f'  Bilder {a}–{b-1}: Median {1000*np.median(err[m]):.0f} mm')
M = np.eye(4); M[:3, :3] = s * R; M[:3, 3] = t
json.dump(list(M.T.flatten()), open(sys.argv[2].replace('.posen.json', '.ausrichtung.json'), 'w'))
