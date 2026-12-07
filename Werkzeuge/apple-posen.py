"""Ersetzt in frames.json die ARKit-Posen durch Apples Photogrammetrie-Posen (in die ARKit-Welt gedreht).
Aufruf: python3 apple-posen.py <Rohdaten-Ordner> <modell.posen.json>   (vorher posenvergleich.py laufen lassen)
Schreibt <Rohdaten-Ordner>/frames-apple.json; Bilder, die Apple nicht einordnen konnte, fallen weg.
Apple richtet alle Bilder gemeinsam aus (Bildmerkmale), ARKit nur nacheinander → Apples Posen driften weniger."""
import json, sys, numpy as np

raw, posen = sys.argv[1], sys.argv[2]
frames = json.load(open(f'{raw}/frames.json'))
apple = {int(k): np.array(v).reshape(4, 4).T for k, v in json.load(open(posen)).items()}
A = np.array(json.load(open(posen.replace('.posen.json', '.ausrichtung.json')))).reshape(4, 4).T
s = np.cbrt(np.linalg.det(A[:3, :3]))
out = []
for i, P in sorted(apple.items()):
    M = np.eye(4)
    M[:3, :3] = A[:3, :3] @ P[:3, :3] / s     # reine Drehung, der Maßstab gilt nur für Orte
    M[:3, 3] = A[:3, :3] @ P[:3, 3] + A[:3, 3]
    out.append({**frames[i], 'pose': list(M.T.flatten())})
json.dump(out, open(f'{raw}/frames-apple.json', 'w'))
print(f'{len(out)} von {len(frames)} Bildern mit Apple-Pose → frames-apple.json')
