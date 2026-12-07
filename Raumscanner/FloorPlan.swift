import Foundation
import simd

/// Eine Strecke im Grundriss (Draufsicht, Meter). x = Welt-x, y = Welt-z.
struct Segment: Codable {
    var start: SIMD2<Float>
    var end: SIMD2<Float>
    var length: Float { simd_distance(start, end) }
}

/// 2D-Grundriss, unabhängig von RoomPlan, damit er testbar und speicherbar ist.
struct FloorPlan: Codable {
    var walls: [Segment] = []
    var doors: [Segment] = []
    var windows: [Segment] = []
    var floors: [[SIMD2<Float>]] = []  // ein Polygon pro Raum

    var area: Float { floors.reduce(0) { $0 + polygonArea($1) } }
}

/// Wand/Tür/Fenster: RoomPlan legt die Mitte in transform.columns.3, die lokale x-Achse entlang der Breite.
func segment(transform t: simd_float4x4, width: Float) -> Segment {
    let center = SIMD2(t.columns.3.x, t.columns.3.z)
    let dir = simd_normalize(SIMD2(t.columns.0.x, t.columns.0.z))
    return Segment(start: center - dir * width / 2, end: center + dir * width / 2)
}

/// Bodenecken liegen im lokalen Koordinatensystem der Fläche; in Weltkoordinaten bringen, Höhe weglassen.
func floorPolygon(transform t: simd_float4x4, corners: [SIMD3<Float>]) -> [SIMD2<Float>] {
    corners.map { let p = t * SIMD4($0, 1); return SIMD2(p.x, p.z) }
}

/// Fläche eines Polygons in m². Die Ecken kommen der Reihe nach, im oder gegen den Uhrzeigersinn.
func polygonArea(_ points: [SIMD2<Float>]) -> Float {
    guard points.count > 2 else { return 0 }
    // Gaußsche Trapezformel; Betrag, weil RoomPlan die Ecken in beliebiger Umlaufrichtung liefert.
    let sum = points.indices.reduce(Float(0)) { acc, i in
        let a = points[i], b = points[(i + 1) % points.count]
        return acc + a.x * b.y - b.x * a.y
    }
    return abs(sum) / 2
}
