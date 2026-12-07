import Foundation
import simd

/// Merkt sich, in welche Richtungen die Kamera schon geschaut hat, und sagt, wohin als Nächstes.
/// 12 Richtungen à 30° rundherum, dazu Boden und Decke.
struct CoverageGuide {
    static let sectorCount = 12
    private static let dwellTicks = 3      // so oft muss die Kamera in eine Richtung zeigen, bis sie zählt
    private static let tilt: Float = 0.6   // ab ca. 35° nach oben/unten zählt es als Decke/Boden

    enum Hint: Equatable { case turnLeft, turnRight, keepPanning, floor, ceiling, done }

    private var ticks = [Int](repeating: 0, count: sectorCount + 2)  // + Boden, Decke
    private(set) var yaw: Float = 0  // Blickrichtung im Bogenmaß; nach links drehen = größer

    var sectors: [Bool] { ticks.prefix(Self.sectorCount).map { $0 >= Self.dwellTicks } }
    var floorSeen: Bool { ticks[Self.sectorCount] >= Self.dwellTicks }
    var ceilingSeen: Bool { ticks[Self.sectorCount + 1] >= Self.dwellTicks }

    /// forward = Blickrichtung der Kamera in Weltkoordinaten.
    mutating func update(forward f: SIMD3<Float>) {
        yaw = atan2(-f.x, -f.z)
        let pitch = asin(simd_clamp(f.y, -1, 1))
        let i = pitch > Self.tilt ? Self.sectorCount + 1 : pitch < -Self.tilt ? Self.sectorCount : sector(yaw)
        ticks[i] += 1
    }

    func sector(_ angle: Float) -> Int {
        let n = Self.sectorCount
        let i = Int((angle / (2 * .pi) * Float(n)).rounded())
        return ((i % n) + n) % n
    }

    var hint: Hint {
        let n = Self.sectorCount, current = sector(yaw), seen = sectors
        // Kürzester Weg (in Sektoren, mit Vorzeichen) zur nächsten fehlenden Richtung.
        let steps = seen.indices.filter { !seen[$0] }.map { i -> Int in
            let d = ((i - current) % n + n) % n
            return d > n / 2 ? d - n : d
        }
        if let best = steps.min(by: { abs($0) < abs($1) }) {
            return best > 0 ? .turnLeft : best < 0 ? .turnRight : .keepPanning
        }
        if !floorSeen { return .floor }
        if !ceilingSeen { return .ceiling }
        return .done
    }
}
