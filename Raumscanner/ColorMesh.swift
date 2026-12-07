import Foundation
import simd

/// Geschlossene Oberfläche aus dem LiDAR-Netz von ARKit (Weltkoordinaten, Meter).
/// Jede Ecke bekommt die Kamerafarbe der Punktwolke an dieser Stelle – so sieht der Raum aus wie in echt.
struct ColorMesh {
    var vertices: [SIMD3<Float>] = []
    var faces: [UInt32] = []  // je 3 Indizes = ein Dreieck
    var colors: [SIMD3<UInt8>] = []

    /// Teilt Kanten, die länger als maxEdge sind, in der Mitte – so lange, bis keine mehr zu lang ist.
    /// ARKit macht flache Wände aus großen Dreiecken (5–30 cm); dort sitzen Poster, und mehr Ecken heißt mehr Farbdetail.
    /// Ob eine Kante lang ist, hängt nur von der Kante ab, also teilen beide Nachbardreiecke sie gleich: keine Risse.
    func refined(maxEdge: Float = 0.02, passes: Int = 4) -> ColorMesh {
        var m = self
        let limit = maxEdge * maxEdge
        for _ in 0..<passes {
            var out = ColorMesh(vertices: m.vertices)
            var mids: [UInt64: UInt32] = [:]
            func long(_ a: UInt32, _ b: UInt32) -> Bool { simd_distance_squared(m.vertices[Int(a)], m.vertices[Int(b)]) > limit }
            func mid(_ a: UInt32, _ b: UInt32) -> UInt32 {
                let key = UInt64(min(a, b)) << 32 | UInt64(max(a, b))
                if let i = mids[key] { return i }
                let i = UInt32(out.vertices.count)
                out.vertices.append((m.vertices[Int(a)] + m.vertices[Int(b)]) / 2)
                mids[key] = i
                return i
            }
            for t in stride(from: 0, to: m.faces.count - 2, by: 3) {
                var (a, b, c) = (m.faces[t], m.faces[t + 1], m.faces[t + 2])
                let n = [long(a, b), long(b, c), long(c, a)].filter { $0 }.count
                // Drehen (behält die Drehrichtung, sonst zeigen Flächen nach hinten), bis das Muster vorne liegt:
                // bei 1 langen Kante ist es a–b, bei 2 langen ist c–a die kurze.
                for _ in 0..<3 where (n == 1 && !long(a, b)) || (n == 2 && long(c, a)) { (a, b, c) = (b, c, a) }
                switch n {
                case 0: out.faces += [a, b, c]
                case 1: let ab = mid(a, b); out.faces += [a, ab, c, ab, b, c]
                case 2: let ab = mid(a, b), bc = mid(b, c); out.faces += [a, ab, bc, ab, b, bc, a, bc, c]
                default: let ab = mid(a, b), bc = mid(b, c), ca = mid(c, a); out.faces += [a, ab, ca, ab, b, bc, ca, bc, c, ab, bc, ca]
                }
            }
            let done = out.vertices.count == m.vertices.count
            m = out
            if done { break }
        }
        return m
    }

    /// Färbt jede Ecke: zuerst aus den Keyframes (mit viewScore gewichtet), wo keins sie sieht aus der Punktwolke.
    /// Wo die Kamera nie scharf hingesehen hat, wird die Farbe Ring für Ring von den Nachbarecken übernommen;
    /// nur was dann noch fehlt, bleibt grau.
    mutating func paint(from cloud: PointCloud, keyframes: [Keyframe] = [], fillRings: Int = 40) {
        var known = keyframeColors(keyframes)
        for i in known.indices where known[i] == nil { known[i] = cloud.color(near: vertices[i]).map(SIMD3<Float>.init) }
        var sums = [SIMD3<Float>](repeating: .zero, count: vertices.count)
        var counts = [Float](repeating: 0, count: vertices.count)
        for _ in 0..<fillRings {
            for t in stride(from: 0, to: faces.count - 2, by: 3) {
                let a = Int(faces[t]), b = Int(faces[t + 1]), c = Int(faces[t + 2])
                for (i, j, k) in [(a, b, c), (b, c, a), (c, a, b)] where known[i] == nil {
                    if let cj = known[j] { sums[i] += cj; counts[i] += 1 }
                    if let ck = known[k] { sums[i] += ck; counts[i] += 1 }
                }
            }
            var changed = false
            for i in known.indices where known[i] == nil && counts[i] > 0 {
                known[i] = sums[i] / counts[i]
                changed = true
            }
            guard changed else { break }
            sums = sums.map { _ in .zero }
            counts = counts.map { _ in 0 }
        }
        colors = known.map { SIMD3<UInt8>(($0 ?? SIMD3(repeating: 128)).rounded(.toNearestOrEven)) }
    }

    private func keyframeColors(_ keyframes: [Keyframe]) -> [SIMD3<Float>?] {
        var out = [SIMD3<Float>?](repeating: nil, count: vertices.count)
        guard !keyframes.isEmpty else { return out }
        let normals = vertexNormals(), inverses = keyframes.map(\.pose.inverse)
        let n = vertices.count, chunk = 4096
        out.withUnsafeMutableBufferPointer { out in
            DispatchQueue.concurrentPerform(iterations: (n + chunk - 1) / chunk) { c in
                for i in c * chunk..<min(n, (c + 1) * chunk) {
                    var sum = SIMD3<Float>.zero, w: Float = 0
                    for (k, inv) in zip(keyframes, inverses) {
                        guard let v = k.view(of: vertices[i], normal: normals[i], worldToCamera: inv) else { continue }
                        let s = viewScore(distance: v.distance, facing: v.facing, motion: k.motion)
                        sum += SIMD3<Float>(v.color) * s
                        w += s
                    }
                    if w > 0 { out[i] = sum / w }
                }
            }
        }
        return out
    }

    /// Flächengewichtete Normale pro Ecke (Drehrichtung der Dreiecke wie bei ARKit: nach außen zum Betrachter).
    func vertexNormals() -> [SIMD3<Float>] {
        var n = [SIMD3<Float>](repeating: .zero, count: vertices.count)
        for t in stride(from: 0, to: faces.count - 2, by: 3) {
            let a = Int(faces[t]), b = Int(faces[t + 1]), c = Int(faces[t + 2])
            let f = simd_cross(vertices[b] - vertices[a], vertices[c] - vertices[a])
            n[a] += f; n[b] += f; n[c] += f
        }
        return n.map { simd_length($0) > 0 ? simd_normalize($0) : $0 }
    }

    /// Verschweißt Ecken, die (fast) aufeinander liegen – ARKits Netzstücke überlappen an ihren Grenzen deckungsgleich
    /// (Nähte, doppelte Flächen). Doppelte und entartete Dreiecke fallen weg. Vor dem Färben aufrufen.
    /// shortcut: Rundung auf ein 1-mm-Raster, zwei Ecken knapp beidseits einer Rastergrenze bleiben getrennt; reicht für ARKits exakte Doppelungen.
    func welded(tolerance: Float = 0.001) -> ColorMesh {
        var out = ColorMesh()
        var map = [UInt32](), seen: [SIMD3<Int32>: UInt32] = [:]
        map.reserveCapacity(vertices.count)
        for v in vertices {
            let key = SIMD3<Int32>((v / tolerance).rounded(.toNearestOrEven))
            if let i = seen[key] { map.append(i); continue }
            seen[key] = UInt32(out.vertices.count)
            map.append(UInt32(out.vertices.count))
            out.vertices.append(v)
        }
        var known = Set<SIMD3<UInt32>>()
        for t in stride(from: 0, to: faces.count - 2, by: 3) {
            let a = map[Int(faces[t])], b = map[Int(faces[t + 1])], c = map[Int(faces[t + 2])]
            guard a != b, b != c, c != a else { continue }
            let sorted = [a, b, c].sorted()
            guard known.insert(SIMD3(sorted[0], sorted[1], sorted[2])).inserted else { continue }
            out.faces += [a, b, c]
        }
        return out
    }

    /// Ohne lose Netzfetzen (zusammenhängende Teile mit weniger als minVertices Ecken) – meist Splitter von Kleidung,
    /// Personen oder Spiegelungen, die grau und zerrissen im Raum schweben. Vor dem Färben aufrufen.
    func withoutFragments(minVertices: Int = 200) -> ColorMesh {
        var parent = Array(vertices.indices)
        func root(_ i: Int) -> Int {
            var i = i
            while parent[i] != i { parent[i] = parent[parent[i]]; i = parent[i] }
            return i
        }
        for t in stride(from: 0, to: faces.count - 2, by: 3) {
            let a = root(Int(faces[t]))
            parent[root(Int(faces[t + 1]))] = a
            parent[root(Int(faces[t + 2]))] = a
        }
        var size = [Int](repeating: 0, count: vertices.count)
        for i in vertices.indices { size[root(i)] += 1 }
        var out = ColorMesh(), map = [UInt32?](repeating: nil, count: vertices.count)
        for t in stride(from: 0, to: faces.count - 2, by: 3) where size[root(Int(faces[t]))] >= minVertices {
            for i in faces[t..<t + 3] {
                if map[Int(i)] == nil { map[Int(i)] = UInt32(out.vertices.count); out.vertices.append(vertices[Int(i)]) }
                out.faces.append(map[Int(i)]!)
            }
        }
        return out
    }

    /// Zieht Ecken auf nahe RoomPlan-Wände und den Boden, wenn ihre Fläche ungefähr parallel liegt (Möbel bleiben).
    /// Macht wellige Wände eben – echte Unebenheiten unter 3 cm (Bilderrahmen, Steckdosen) gehen dabei verloren.
    mutating func snap(to planes: [SnapPlane]) {
        let normals = vertexNormals()
        for i in vertices.indices { vertices[i] = snapped(vertices[i], normal: normals[i], to: planes) }
    }

    /// Binäres PLY mit Ecken, Farben und Dreiecken – Blender: Datei → Import → PLY.
    func ply() -> Data { plyData(vertices: vertices, colors: colors, faces: faces) }
}

/// PLY-Datei; ohne faces wird es eine reine Punktwolke.
func plyData(vertices: [SIMD3<Float>], colors: [SIMD3<UInt8>], faces: [UInt32] = []) -> Data {
    let faceHeader = faces.isEmpty ? "" : "element face \(faces.count / 3)\nproperty list uchar uint vertex_indices\n"
    var d = Data("""
    ply
    format binary_little_endian 1.0
    element vertex \(vertices.count)
    property float x
    property float y
    property float z
    property uchar red
    property uchar green
    property uchar blue
    \(faceHeader)end_header

    """.utf8)
    d.reserveCapacity(d.count + vertices.count * 15 + faces.count / 3 * 13)
    for (p, c) in zip(vertices, colors) {
        for v in [p.x, p.y, p.z] { withUnsafeBytes(of: v.bitPattern.littleEndian) { d.append(contentsOf: $0) } }
        d.append(contentsOf: [c.x, c.y, c.z])
    }
    for t in stride(from: 0, to: faces.count - 2, by: 3) {
        d.append(3)
        for i in faces[t..<t + 3] { withUnsafeBytes(of: i.littleEndian) { d.append(contentsOf: $0) } }
    }
    return d
}

/// Eine Wand- oder Bodenebene aus RoomPlan, auf die nahe Punkte gezogen werden.
struct SnapPlane {
    let center: SIMD3<Float>, normal: SIMD3<Float>, u: SIMD3<Float>, v: SIMD3<Float>
    let half: SIMD2<Float>  // halbe Breite/Höhe; .infinity für den Boden

    /// RoomPlan-Wand: lokales x = entlang der Wand, y = hoch, z = Normale.
    init(wall t: simd_float4x4, size: SIMD3<Float>) {
        center = SIMD3(t.columns.3.x, t.columns.3.y, t.columns.3.z)
        u = SIMD3(t.columns.0.x, t.columns.0.y, t.columns.0.z)
        v = SIMD3(t.columns.1.x, t.columns.1.y, t.columns.1.z)
        normal = SIMD3(t.columns.2.x, t.columns.2.y, t.columns.2.z)
        half = SIMD2(size.x, size.y) / 2
    }

    init(floorAt y: Float) {
        center = [0, y, 0]; normal = [0, 1, 0]; u = [1, 0, 0]; v = [0, 0, 1]
        half = SIMD2(repeating: .infinity)
    }
}

/// p auf die nächste Ebene innerhalb maxDistance projiziert (5 cm Rand über die Wandkante hinaus erlaubt).
/// Mit normal nur, wenn die Fläche fast parallel zur Ebene liegt; ohne (Punktwolke) nur nach Abstand.
func snapped(_ p: SIMD3<Float>, normal n: SIMD3<Float>?, to planes: [SnapPlane], maxDistance: Float = 0.03) -> SIMD3<Float> {
    var best: (d: Float, plane: SnapPlane)?
    for pl in planes {
        let r = p - pl.center, d = simd_dot(r, pl.normal)
        guard abs(d) < maxDistance, abs(d) < abs(best?.d ?? .infinity),
              abs(simd_dot(r, pl.u)) <= pl.half.x + 0.05, abs(simd_dot(r, pl.v)) <= pl.half.y + 0.05 else { continue }
        if let n, abs(simd_dot(n, pl.normal)) < 0.8 { continue }
        best = (d, pl)
    }
    guard let best else { return p }
    return p - best.d * best.plane.normal
}
