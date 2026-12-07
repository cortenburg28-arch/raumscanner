import Foundation
import simd

/// Farbige Punktwolke (Meter, y nach oben). Ein Punkt pro Würfel, Standard 1 cm
/// (feiner bringt nichts: das LiDAR misst selbst nur auf etwa 1 cm genau, die Flächen würden nur unscharf und dick).
/// Die Farbe ist der gewichtete Mittelwert aller Blicke auf diesen Würfel; hits zählt die Blicke.
struct PointCloud {
    let voxel: Float
    private(set) var points: [SIMD3<Float>] = []
    private(set) var lo = SIMD3<Float>(repeating: .infinity)
    private(set) var hi = SIMD3<Float>(repeating: -.infinity)
    private var colorSums: [SIMD3<Float>] = []
    private var weights: [Float] = []
    private(set) var hits: [UInt32] = []
    private var index: [SIMD3<Int32>: Int] = [:]

    init(voxel: Float = 0.01) { self.voxel = voxel }

    mutating func add(_ p: SIMD3<Float>, color: SIMD3<UInt8>, weight: Float = 1) {
        add(p, colorSum: SIMD3<Float>(color) * weight, weight: weight, hits: 1)
    }

    private mutating func add(_ p: SIMD3<Float>, colorSum: SIMD3<Float>, weight: Float, hits h: UInt32) {
        let key = SIMD3<Int32>(p / voxel, rounding: .down)
        if let i = index[key] {
            colorSums[i] += colorSum
            weights[i] += weight
            hits[i] += h
            return
        }
        index[key] = points.count
        points.append(p)
        colorSums.append(colorSum)
        weights.append(weight)
        hits.append(h)
        lo = simd_min(lo, p)
        hi = simd_max(hi, p)
    }

    /// Fügt eine andere Wolke ein, deren Punkte erst mit transform verschoben werden (z. B. von Anker- in Weltkoordinaten).
    mutating func add(_ other: PointCloud, transform t: simd_float4x4) {
        for i in other.points.indices {
            let w = t * SIMD4(other.points[i], 1)
            add(SIMD3(w.x, w.y, w.z), colorSum: other.colorSums[i], weight: other.weights[i], hits: other.hits[i])
        }
    }

    /// Ohne Würfel, die seltener als minHits gesehen wurden – das sind meist Ausreißer.
    func pruned(minHits: UInt32) -> PointCloud {
        var out = PointCloud(voxel: voxel)
        for i in points.indices where hits[i] >= minHits {
            out.add(points[i], colorSum: colorSums[i], weight: weights[i], hits: hits[i])
        }
        return out
    }

    func color(at i: Int) -> SIMD3<UInt8> {
        SIMD3<UInt8>(simd_clamp(colorSums[i] / weights[i], .zero, SIMD3(repeating: 255)).rounded(.toNearestOrEven))
    }

    var colors: [SIMD3<UInt8>] { points.indices.map(color(at:)) }

    /// Kopie mit Punkten auf nahe Wände/Boden gezogen – nur für den Export, die Würfelsuche (color(near:)) nutzt weiter die alten Lagen.
    func snapped(to planes: [SnapPlane]) -> PointCloud {
        var c = self
        c.points = points.map { Raumscanner.snapped($0, normal: nil, to: planes) }
        return c
    }

    /// Binäres PLY mit Farben – öffnet in Blender (Datei → Import → PLY), MeshLab, CloudCompare.
    func ply() -> Data { plyData(vertices: points, colors: colors) }

    /// Farbe der Punktwolke an einer beliebigen Stelle, z. B. an einer Ecke des LiDAR-Netzes.
    /// nil, wenn in der Nähe nichts gesehen wurde.
    /// Erst ±1 Würfel; findet sich dort nichts, ±3 (Netzecken liegen im Mittel 1,5 cm neben der Wolke).
    func color(near p: SIMD3<Float>) -> SIMD3<UInt8>? { color(near: p, reach: 1) ?? color(near: p, reach: 3) }

    private func color(near p: SIMD3<Float>, reach r: Int32) -> SIMD3<UInt8>? {
        let key = SIMD3<Int32>(p / voxel, rounding: .down)
        // Nachbarwürfel, nach Abstand gewichtet (Gauß, σ = 1 Würfel): der nächste zählt fast allein → Poster bleiben scharf;
        // flaches Mitteln über 6 cm hat sie verwischt, nur den nächsten zu nehmen gab Sprenkel. Oft/nah gesehene zählen mehr.
        let twoSigma2: Float = 2 * voxel * voxel
        var sum = SIMD3<Float>.zero, w: Float = 0
        for dx: Int32 in -r...r { for dy: Int32 in -r...r { for dz: Int32 in -r...r {
            guard let i = index[key &+ SIMD3(dx, dy, dz)] else { continue }
            let g = exp(-simd_distance_squared(points[i], p) / twoSigma2)
            sum += colorSums[i] * g
            w += weights[i] * g
        } } }
        guard w > 0 else { return nil }
        return SIMD3<UInt8>(simd_clamp(sum / w, .zero, SIMD3(repeating: 255)).rounded(.toNearestOrEven))
    }
}

/// Tiefenpixel (in Kamerabild-Koordinaten) → Weltpunkt.
/// ARKit-Kamera: schaut entlang -z, y nach oben; im Bild zeigt v nach unten.
func unproject(pixel p: SIMD2<Float>, depth d: Float, intrinsics K: simd_float3x3, cameraTransform T: simd_float4x4) -> SIMD3<Float> {
    let x = (p.x - K[2][0]) / K[0][0] * d
    let y = -(p.y - K[2][1]) / K[1][1] * d
    let w = T * SIMD4(x, y, -d, 1)
    return SIMD3(w.x, w.y, w.z)
}

/// Kamerafarbe (YCbCr, volle Spanne) → RGB.
func rgb(y: UInt8, cb: UInt8, cr: UInt8) -> SIMD3<UInt8> {
    let Y = Float(y), Cb = Float(cb) - 128, Cr = Float(cr) - 128
    let c = SIMD3(Y + 1.402 * Cr, Y - 0.344136 * Cb - 0.714136 * Cr, Y + 1.772 * Cb)
    return SIMD3<UInt8>(simd_clamp(c, .zero, SIMD3(repeating: 255)).rounded(.toNearestOrEven))
}
