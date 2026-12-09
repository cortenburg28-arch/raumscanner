"""Baut auf dem Mac aus den Rohdaten eine neue Form mit korrigierten Posen.
Aufruf: python3 fusion.py <Rohdaten-Ordner> <Scan-Ordner> [Start-Posen, z. B. frames-apple.json]
1. Posen: jedes Tiefenbild per ICP (Punkt-zu-Ebene) an alle *zeitlich fernen* Bilder anlegen, Korrekturen über die Zeit glätten.
   Ziel: die zweite Runde fällt auf die erste – ohne Bildmuster, nur über die Tiefe (klappt auch an weißen Wänden).
   → <Rohdaten>/frames-icp.json
2. Form: alle Tiefenbilder mit den neuen Posen in ein TSDF-Gitter (1 cm) mitteln, Oberfläche per „Surface Nets“ ziehen.
   → <Scan>/fusion/echtmodell.ply (gleiches Format wie die App; danach mit neufaerben einfärben)"""
import json, os, sys, time, numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.ndimage import gaussian_filter1d

raw, scan = sys.argv[1], sys.argv[2]
frames = json.load(open(f'{raw}/frames.json'))
poses = np.array([np.array(f['pose']).reshape(4, 4).T for f in frames])
t0 = time.time()
def log(s): print(f'{time.time() - t0:6.1f} s  {s}', flush=True)

def correction_rows(C):  # 4×4-Korrekturen ↔ Zeilen (Drehvektor, Verschiebung), zum Interpolieren über die Zeit
    return np.hstack([Rotation.from_matrix(C[:, :3, :3]).as_rotvec(), C[:, :3, 3]])

if len(sys.argv) > 3:  # Start-Posen, z. B. frames-apple.json (Photogrammetrie): driftärmer als ARKit, aber lückig
    start = {f['image']: np.array(f['pose']).reshape(4, 4).T for f in json.load(open(f'{raw}/{sys.argv[3]}'))}
    have = np.array([f['image'] in start for f in frames])
    C = np.array([start[f['image']] @ np.linalg.inv(P) for f, P in zip(frames, poses) if f['image'] in start])
    rows = correction_rows(C)
    full = np.array([np.interp(np.arange(len(frames)), np.flatnonzero(have), rows[:, c]) for c in range(6)]).T  # Lücken: Nachbarn
    for k in range(len(frames)):
        D = np.eye(4); D[:3, :3] = Rotation.from_rotvec(full[k, :3]).as_matrix(); D[:3, 3] = full[k, 3:]
        poses[k] = D @ poses[k]
    log(f'Start-Posen aus {sys.argv[3]}: {have.sum()} von {len(frames)}, Rest interpoliert')

def cam_points(f, step):
    """Tiefenpixel (hohe Sicherheit, 0,3–3 m) → Punkte im Kamerasystem (ARKit: Kamera schaut -z)."""
    w, h = f['depthWidth'], f['depthHeight']
    d = np.fromfile(f'{raw}/{f["depth"]}', '<f4').reshape(h, w)
    ok = (d > 0.3) & (d < 3.0)
    if f['confidence']: ok &= np.fromfile(f'{raw}/{f["confidence"]}', 'u1').reshape(h, w) >= 2
    mask = np.zeros_like(ok); mask[::step, ::step] = True; ok &= mask
    j, i = np.nonzero(ok); z = d[ok]
    K = np.array(f['intrinsics']).reshape(3, 3).T
    u = (i + 0.5) * f['width'] / w; v = (j + 0.5) * f['height'] / h
    return np.stack([(u - K[0, 2]) / K[0, 0] * z, -(v - K[1, 2]) / K[1, 1] * z, -z], 1)

def world(P, p): return p @ P[:3, :3].T + P[:3, 3]

# ---------- 1. Posen per ICP ----------
local = [cam_points(f, 4) for f in frames]
far = 20  # Bilder näher als 20 Schritte (~2 m Weg) dürfen sich nicht gegenseitig festhalten
for outer, maxd in enumerate((0.08, 0.06, 0.04, 0.03, 0.03)):  # mehr Runden brachten im Test nichts mehr
    model = np.concatenate([world(P, p) for P, p in zip(poses, local)])
    fid = np.concatenate([np.full(len(p), k) for k, p in enumerate(local)])
    tree = cKDTree(model)
    _, nb = tree.query(model[::3], k=12, workers=-1)  # Normalen aus Nachbarschaft (jeder 3. Punkt reicht als Ziel)
    targets, tfid = model[::3], fid[::3]
    nbp = model[nb] - model[nb].mean(1, keepdims=True)
    normals = np.linalg.eigh(np.einsum('nki,nkj->nij', nbp, nbp))[1][:, :, 0]
    ttree = cKDTree(targets)

    delta = np.zeros((len(frames), 6))
    for k, p in enumerate(local):
        T = np.eye(4)
        for _ in range(3):
            q = world(T @ poses[k], p)
            dist, idx = ttree.query(q, k=16, workers=-1)
            okn = np.abs(tfid[idx] - k) > far
            first = okn.argmax(1); has = okn.any(1)
            j = idx[np.arange(len(q)), first]; dj = dist[np.arange(len(q)), first]
            m = has & (dj < maxd)
            if m.sum() < 200: break
            n, src, dst = normals[j[m]], q[m], targets[j[m]]
            A = np.hstack([np.cross(src, n), n]); b = np.einsum('ij,ij->i', dst - src, n)
            x = np.linalg.lstsq(A, b, rcond=None)[0]
            D = np.eye(4); D[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix(); D[:3, 3] = x[3:]
            T = D @ T
        delta[k, :3] = Rotation.from_matrix(T[:3, :3]).as_rotvec(); delta[k, 3:] = T[:3, 3]
    delta = gaussian_filter1d(delta, 2, axis=0)  # Drift ist langsam: Einzelausreißer glätten
    delta -= delta.mean(0)                       # Welt nicht als Ganzes verschieben (RoomPlan-Wände bleiben gültig)
    for k in range(len(frames)):
        D = np.eye(4); D[:3, :3] = Rotation.from_rotvec(delta[k, :3]).as_matrix(); D[:3, 3] = delta[k, 3:]
        poses[k] = D @ poses[k]
    log(f'ICP-Runde {outer + 1}: Korrektur Median {1000 * np.median(np.linalg.norm(delta[:, 3:], axis=1)):.1f} mm, '
        f'max {1000 * np.linalg.norm(delta[:, 3:], axis=1).max():.1f} mm')

json.dump([{**f, 'pose': list(P.T.flatten())} for f, P in zip(frames, poses)], open(f'{raw}/frames-icp.json', 'w'))

# ---------- 2. TSDF-Gitter ----------
vox, trunc = 0.01, 0.04
pts = [world(P, cam_points(f, 1)) for f, P in zip(frames, poses)]
allp = np.concatenate(pts)
lo = np.quantile(allp, 0.001, axis=0) - 0.1; hi = np.quantile(allp, 0.999, axis=0) + 0.1
dims = np.ceil((hi - lo) / vox).astype(int) + 1
log(f'Gitter {dims.tolist()} = {dims.prod() / 1e6:.0f} Mio. Würfel')
sdf_sum = np.zeros(dims.prod(), np.float32); wsum = np.zeros(dims.prod(), np.float32)
offsets = np.arange(-trunc, trunc + 1e-6, vox / 2)
for f, P in zip(frames, poses):
    c = cam_points(f, 1)
    z = -c[:, 2]
    flats, vals = [], []
    for t in offsets:  # entlang des Sehstrahls: vor der Fläche positiv (frei), dahinter negativ
        g = np.floor((world(P, c * ((z + t) / z)[:, None]) - lo) / vox + 0.5).astype(int)
        ok = np.all((g >= 0) & (g < dims), 1)
        flats.append(np.ravel_multi_index(g[ok].T, dims)); vals.append(np.full(ok.sum(), -t / trunc))
    flat = np.concatenate(flats)
    sdf_sum += np.bincount(flat, np.concatenate(vals), len(sdf_sum)).astype(np.float32)
    wsum += np.bincount(flat, minlength=len(wsum)).astype(np.float32)
log('Tiefenbilder eingetragen')
seen = wsum > 0
sdf = np.where(seen, sdf_sum / np.maximum(wsum, 1), 1).reshape(dims)
seen = seen.reshape(dims)

# ---------- 3. Surface Nets: eine Ecke pro Würfel mit Vorzeichenwechsel, ein Viereck pro gekreuzter Gitterkante ----------
inside = sdf < 0
corners = [(a, b, c) for a in (0, 1) for b in (0, 1) for c in (0, 1)]
X, Y, Z = dims - 1
def cube(a, b, c, arr): return arr[a:a + X, b:b + Y, c:c + Z]
# Nur gesehene Gitterpunkte zählen; ungesehene sind „unbekannt“ (nicht „frei“) – früher mussten alle 8 gesehen sein → Löcher.
anyin = np.zeros((X, Y, Z), bool); anyout = np.zeros((X, Y, Z), bool)
for a, b, c in corners:
    anyin |= cube(a, b, c, inside & seen); anyout |= cube(a, b, c, ~inside & seen)
active = anyin & anyout
vid = -np.ones((X, Y, Z), np.int64); vid[active] = np.arange(active.sum())
# Lage der Ecke im Würfel: Mittel der Nullstellen auf seinen 12 Kanten
acc = np.zeros((active.sum(), 3)); cnt = np.zeros(active.sum())
ai = np.argwhere(active)
for (a0, b0, c0), (a1, b1, c1) in [(p, q) for p in corners for q in corners if sum(abs(np.subtract(p, q))) == 1 and p < q]:
    s0 = sdf[ai[:, 0] + a0, ai[:, 1] + b0, ai[:, 2] + c0]; s1 = sdf[ai[:, 0] + a1, ai[:, 1] + b1, ai[:, 2] + c1]
    k0 = seen[ai[:, 0] + a0, ai[:, 1] + b0, ai[:, 2] + c0]; k1 = seen[ai[:, 0] + a1, ai[:, 1] + b1, ai[:, 2] + c1]
    cross = ((s0 < 0) != (s1 < 0)) & k0 & k1
    tt = np.where(cross, s0 / np.where(cross, s0 - s1, 1), 0)
    pos = np.array([a0, b0, c0]) + tt[:, None] * (np.array([a1, b1, c1]) - np.array([a0, b0, c0]))
    acc[cross] += pos[cross]; cnt[cross] += 1
verts = lo + (ai + np.where(cnt[:, None] > 0, acc / np.maximum(cnt, 1)[:, None], 0.5)) * vox
faces = []
for axis in range(3):  # Kante entlang axis zwischen Gitterpunkt g und g+e; die 4 Würfel drumherum bilden ein Viereck
    e = np.eye(3, dtype=int)[axis]; u, v = [x for x in range(3) if x != axis]
    lo_s = tuple(slice(0, dims[i] - e[i]) for i in range(3)); hi_s = tuple(slice(e[i], dims[i]) for i in range(3))
    g = np.argwhere((inside[lo_s] != inside[hi_s]) & seen[lo_s] & seen[hi_s])
    g = g[(g[:, u] >= 1) & (g[:, v] >= 1) & (g[:, u] < [X, Y, Z][u]) & (g[:, v] < [X, Y, Z][v]) & (g[:, axis] < [X, Y, Z][axis])]
    def at(du, dv):
        h = g.copy(); h[:, u] -= du; h[:, v] -= dv; return vid[h[:, 0], h[:, 1], h[:, 2]]
    q = np.stack([at(1, 1), at(0, 1), at(0, 0), at(1, 0)], 1)
    ok = (q >= 0).all(1); q = q[ok]
    # Ins Freie zeigt die Kante selbst: liegt g innen, ist +axis frei, sonst -axis. Exakt statt aus verrauschtem Gradienten.
    free = np.where(inside[g[ok, 0], g[ok, 1], g[ok, 2]], 1.0, -1.0)[:, None] * e
    for tri in (q[:, [0, 1, 2]], q[:, [0, 2, 3]]):
        n = np.cross(verts[tri[:, 1]] - verts[tri[:, 0]], verts[tri[:, 2]] - verts[tri[:, 0]])
        flip = np.einsum('ij,ij->i', n, free) < 0
        tri[flip] = tri[flip][:, [0, 2, 1]]
        faces.append(tri)
faces = np.concatenate(faces)
log(f'Form: {len(verts)} Ecken, {len(faces)} Dreiecke')

os.makedirs(f'{scan}/fusion', exist_ok=True)
with open(f'{scan}/fusion/echtmodell.ply', 'wb') as fh:
    fh.write(f'ply\nformat binary_little_endian 1.0\nelement vertex {len(verts)}\nproperty float x\nproperty float y\nproperty float z\n'
             f'property uchar red\nproperty uchar green\nproperty uchar blue\nelement face {len(faces)}\n'
             f'property list uchar uint vertex_indices\nend_header\n'.encode())
    vd = np.zeros(len(verts), [('p', '<f4', 3), ('c', 'u1', 3)]); vd['p'] = verts; vd['c'] = 128
    fd = np.zeros(len(faces), [('n', 'u1'), ('i', '<u4', 3)]); fd['n'] = 3; fd['i'] = faces
    fh.write(vd.tobytes()); fh.write(fd.tobytes())
for name in ('scan.json', 'rooms.json'):  # damit fusion/ wie ein Scan-Ordner aussieht (wanddicke.py braucht rooms.json)
    if os.path.exists(f'{scan}/{name}') and not os.path.exists(f'{scan}/fusion/{name}'): os.link(f'{scan}/{name}', f'{scan}/fusion/{name}')
log(f'Gespeichert: {scan}/fusion/echtmodell.ply')
