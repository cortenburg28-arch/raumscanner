import Testing
import simd
@testable import Raumscanner

private let rect: [SIMD2<Float>] = [[0, 0], [4, 0], [4, 3], [0, 3]]

private func near(_ a: Float, _ b: Float) -> Bool { abs(a - b) < 0.001 }

private func rotationY(_ a: Float, at p: SIMD3<Float>) -> simd_float4x4 {
    var t = simd_float4x4(simd_quatf(angle: a, axis: [0, 1, 0]))
    t.columns.3 = SIMD4(p, 1)
    return t
}

@Test func flaecheRechteck() {
    #expect(near(polygonArea(rect), 12))
    #expect(near(polygonArea(rect.reversed()), 12))  // Umlaufrichtung egal
}

@Test func flaecheLeer() {
    #expect(polygonArea([]) == 0)
    #expect(polygonArea([[0, 0], [1, 1]]) == 0)
}

@Test func wandAusTransform() {
    let s = segment(transform: rotationY(0, at: [2, 1.25, 0]), width: 4)
    #expect(near(s.length, 4))
    #expect(near(s.start.x, 0) && near(s.end.x, 4) && near(s.start.y, 0))
}

/// Erfundener 4 × 3 m Raum, so wie RoomPlan ihn liefern würde.
@Test func rechteckigerRaum() {
    let walls = [
        segment(transform: rotationY(0, at: [2, 1.25, 0]), width: 4),
        segment(transform: rotationY(.pi / 2, at: [4, 1.25, 1.5]), width: 3),
        segment(transform: rotationY(0, at: [2, 1.25, 3]), width: 4),
        segment(transform: rotationY(.pi / 2, at: [0, 1.25, 1.5]), width: 3),
    ]
    // Boden: lokale xy-Ebene, um 90° um x gedreht → liegt in der Welt-xz-Ebene.
    let floorT = simd_float4x4(simd_quatf(angle: .pi / 2, axis: [1, 0, 0]))
    let floor = floorPolygon(transform: floorT, corners: [[0, 0, 0], [4, 0, 0], [4, 3, 0], [0, 3, 0]])

    let plan = FloorPlan(walls: walls, floors: [floor])
    #expect(plan.walls.map(\.length).map { ($0 * 100).rounded() / 100 } == [4, 3, 4, 3])
    #expect(near(plan.area, 12))
}
