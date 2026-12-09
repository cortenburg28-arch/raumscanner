import Foundation
import Testing
import simd
@testable import Raumscanner

private func forward(yawDegrees a: Float, pitch: Float = 0) -> SIMD3<Float> {
    let r = a * .pi / 180  // yaw = atan2(-x, -z)
    return simd_normalize(SIMD3(-sin(r) * cos(pitch), sin(pitch), -cos(r) * cos(pitch)))
}

private func look(_ g: inout CoverageGuide, _ f: SIMD3<Float>) { for _ in 0..<3 { g.update(forward: f) } }

@Test func fuehrungZeigtZurNaechstenLuecke() {
    var g = CoverageGuide()
    look(&g, forward(yawDegrees: 0))
    look(&g, forward(yawDegrees: 30))
    look(&g, forward(yawDegrees: -30))
    look(&g, forward(yawDegrees: 60))  // links ist jetzt weiter erfasst → rechts fehlt näher
    #expect(g.sectors.filter { $0 }.count == 4)
    look(&g, forward(yawDegrees: 0))
    #expect(g.hint == .turnRight)
}

@Test func fuehrungErstNachKurzemHinsehen() {
    var g = CoverageGuide()
    g.update(forward: forward(yawDegrees: 90))
    #expect(!g.sectors[3])  // ein einziger Blick reicht nicht
}

@Test func fuehrungBodenDeckeFertig() {
    var g = CoverageGuide()
    for a in stride(from: Float(0), to: 360, by: 30) { look(&g, forward(yawDegrees: a)) }
    #expect(g.hint == .floor)
    look(&g, forward(yawDegrees: 0, pitch: -1))
    #expect(g.hint == .ceiling)
    look(&g, forward(yawDegrees: 0, pitch: 1))
    #expect(g.hint == .done)
}

@Test func punktwolkeEinPunktProWuerfel() {
    var c = PointCloud()
    c.add([0.001, 0.001, 0.001], color: [255, 0, 0])
    c.add([0.005, 0.005, 0.005], color: [0, 255, 0])  // gleicher 2-cm-Würfel → Farben werden gemittelt
    c.add([0.5, 0, 0], color: [0, 0, 255])
    #expect(c.points.count == 2)
    #expect(c.colors[0] == [128, 128, 0])
    #expect(c.colors[1] == [0, 0, 255])
    #expect(c.hi.x == 0.5)
}

@Test func punktwolkeNaherBlickZaehltMehr() {
    var c = PointCloud()
    c.add([1, 1, 1], color: [255, 0, 0], weight: 3)  // naher, scharfer Blick
    c.add([1, 1, 1], color: [0, 0, 255], weight: 1)  // ferner Blick
    #expect(c.colors == [[191, 0, 64]])
}

@Test func plyKopfUndGroesse() {
    var c = PointCloud()
    c.add([1, 2, 3], color: [10, 20, 30])
    let d = c.ply()
    let text = String(decoding: d, as: UTF8.self)
    #expect(text.hasPrefix("ply\nformat binary_little_endian 1.0\nelement vertex 1\n"))
    let header = text.range(of: "end_header\n")!
    #expect(d.count == text.utf8.distance(from: text.startIndex, to: header.upperBound) + 15)
    #expect(Array(d.suffix(3)) == [10, 20, 30])
}

@Test func unprojectBildmitte() {
    // Kamera am Ursprung, schaut entlang -z: Bildmitte in 2 m Tiefe liegt bei (0, 0, -2).
    let K = simd_float3x3([1000, 0, 0], [0, 1000, 0], [960, 720, 1])
    let p = unproject(pixel: [960, 720], depth: 2, intrinsics: K, cameraTransform: matrix_identity_float4x4)
    #expect(simd_distance(p, [0, 0, -2]) < 0.0001)
    // Pixel rechts unterhalb der Mitte → x positiv, y negativ.
    let q = unproject(pixel: [1460, 1220], depth: 2, intrinsics: K, cameraTransform: matrix_identity_float4x4)
    #expect(simd_distance(q, [1, -1, -2]) < 0.0001)
}

@Test func farbumrechnung() {
    #expect(rgb(y: 128, cb: 128, cr: 128) == [128, 128, 128])
    #expect(rgb(y: 255, cb: 128, cr: 128) == [255, 255, 255])
    #expect(rgb(y: 76, cb: 85, cr: 255).x > 240)  // kräftiges Rot
}

@Test func netzTeiltLangeKantenOhneRisse() {
    // Zwei Dreiecke, die sich die Kante 1–2 teilen; alle Kanten zu lang → je 4 Teile, gemeinsame Mitte nur einmal.
    let m = ColorMesh(vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0]], faces: [0, 1, 2, 2, 1, 3]).refined(maxEdge: 0.9, passes: 1)
    #expect(m.faces.count == 24)
    #expect(m.vertices.count == 4 + 5)
    #expect(m.vertices.contains([0.5, 0.5, 0]))
}

@Test func netzTeiltNurDieLangeKante() {
    // Flaches Dreieck: nur die Grundseite 0–1 ist zu lang → 2 Dreiecke, eine neue Ecke.
    let m = ColorMesh(vertices: [[0, 0, 0], [1, 0, 0], [0.5, 0.1, 0]], faces: [0, 1, 2]).refined(maxEdge: 0.8)
    #expect(m.faces == [0, 3, 2, 3, 1, 2])
    #expect(m.vertices[3] == [0.5, 0, 0])
}

@Test func netzBisAlleKantenKurzSind() {
    let m = ColorMesh(vertices: [[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0]], faces: [0, 1, 2]).refined(maxEdge: 0.02, passes: 10)
    for t in stride(from: 0, to: m.faces.count, by: 3) {
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            #expect(simd_distance(m.vertices[Int(m.faces[t + i])], m.vertices[Int(m.faces[t + j])]) <= 0.02 + 1e-6)
        }
    }
}

@Test func plyMitFlaechen() {
    var m = ColorMesh(vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0]], faces: [0, 1, 2])
    m.colors = [[1, 2, 3], [4, 5, 6], [7, 8, 9]]
    let d = m.ply()
    #expect(String(decoding: d, as: UTF8.self).contains("element face 1\nproperty list uchar uint vertex_indices\nend_header\n"))
    #expect(Array(d.suffix(13)) == [3, 0, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0])
}

@Test func farbeInDerNaeheBleibtScharf() {
    var c = PointCloud()
    c.add([0.005, 0.005, 0.005], color: [255, 0, 0])
    c.add([0.025, 0.005, 0.005], color: [0, 0, 255])  // 2 cm daneben, Nachbarwürfel
    let nahRot = c.color(near: [0.006, 0.005, 0.005])!
    #expect(nahRot.x > 200 && nahRot.z < 55)            // naher Punkt dominiert, kein Matsch-Lila
    let mitte = c.color(near: [0.015, 0.005, 0.005])!               // genau dazwischen: etwa halb/halb
    #expect(abs(Int(mitte.x) - Int(mitte.z)) <= 2 && mitte.x > 120)
    #expect(c.color(near: [1, 1, 1]) == nil)
}

@Test func netzFuelltLueckenVonNachbarn() {
    var c = PointCloud()
    c.add([0, 0, 0], color: [200, 0, 0])
    c.add([0, 1, 0], color: [0, 0, 200])
    // Ecke 2 liegt weit weg von jeder Farbe, Ecke 3 hängt nur an Ecke 2.
    var m = ColorMesh(vertices: [[0, 0, 0], [0, 1, 0], [5, 0, 0], [9, 0, 0]], faces: [0, 1, 2, 2, 1, 3])
    m.paint(from: c)
    #expect(m.colors[2] == [67, 0, 133])  // Blau hängt an beiden Dreiecken → zählt doppelt
    #expect(m.colors[3] != [128, 128, 128])  // zweiter Ring wird auch gefüllt
}

@Test func stueckeWandernMitIhremAnker() {
    // Punkt im Anker-Stück bei (1, 0, 0); ARKit hat den Anker später um 5 cm verschoben → Punkt landet bei (1,05, 0, 0).
    var chunk = PointCloud()
    chunk.add([1, 0, 0], color: [10, 20, 30])
    chunk.add([1, 0, 0], color: [10, 20, 30])
    chunk.add([2, 0, 0], color: [10, 20, 30])  // nur einmal gesehen → Ausreißer
    var moved = matrix_identity_float4x4
    moved.columns.3 = [0.05, 0, 0, 1]
    var world = PointCloud()
    world.add(chunk, transform: moved)
    let clean = world.pruned(minHits: 2)
    #expect(clean.points.count == 1)
    #expect(simd_distance(clean.points[0], [1.05, 0, 0]) < 0.0001)
    #expect(clean.hits == [2])
}

@Test func farbeAuchEtwasWeiterWeg() {
    var c = PointCloud()
    c.add([0.005, 0.005, 0.005], color: [255, 0, 0])
    #expect(c.color(near: [0.03, 0.005, 0.005]) != nil)  // 2,5 cm daneben: zweite Suchstufe findet ihn
    #expect(c.color(near: [0.1, 0.005, 0.005]) == nil)
}

@Test func nahtWirdVerschweisst() {
    // Zwei ARKit-Stücke mit deckungsgleicher Kante (0,1)/(3,4) und einem doppelten Dreieck.
    let m = ColorMesh(vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 0.0002], [1, 0, 0], [1, 1, 0]],
                      faces: [0, 1, 2, 3, 4, 5, 3, 4, 2]).welded()
    #expect(m.vertices.count == 4)
    #expect(m.faces.count == 6)  // drittes Dreieck = erstes → weg
}

@Test func loseFetzenFallenWeg() {
    // Großes Teil (4 Ecken) und ein loses Dreieck (3 Ecken).
    let m = ColorMesh(vertices: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [5, 5, 5], [6, 5, 5], [5, 6, 5]],
                      faces: [0, 1, 2, 2, 1, 3, 4, 5, 6]).withoutFragments(minVertices: 4)
    #expect(m.vertices.count == 4)
    #expect(m.faces == [0, 1, 2, 2, 1, 3])
}

@Test func eckeRastetAufWandEin() {
    // Wand in der Ebene z = 0, 4 m breit, 2,5 m hoch, Mitte bei (0, 1,25, 0).
    var t = matrix_identity_float4x4
    t.columns.3 = [0, 1.25, 0, 1]
    let wall = SnapPlane(wall: t, size: [4, 2.5, 0])
    #expect(snapped([1, 1, 0.02], normal: [0, 0, 1], to: [wall]) == [1, 1, 0])
    #expect(snapped([1, 1, 0.05], normal: [0, 0, 1], to: [wall]) == [1, 1, 0.05])  // zu weit weg
    #expect(snapped([1, 1, 0.02], normal: [1, 0, 0], to: [wall]) == [1, 1, 0.02])  // Möbelseite, nicht parallel
    #expect(snapped([3, 1, 0.02], normal: nil, to: [wall]) == [3, 1, 0.02])        // neben der Wand
}

@Test func keyframeSiehtEckeVonVorn() {
    // Kamera am Ursprung schaut entlang -z; 4×3-Bild, Bildmitte (2, 1,5), Brennweite 2. Wand in 2 m Tiefe.
    let K = simd_float3x3([2, 0, 0], [0, 2, 0], [2, 1.5, 1])
    let rgb = (0..<12).map { SIMD3<UInt8>(UInt8($0), 0, 0) }
    let k = Keyframe(pose: matrix_identity_float4x4, intrinsics: K, width: 4, height: 3, rgb: rgb,
                     depthWidth: 4, depthHeight: 3, depth: Array(repeating: 2, count: 12), motion: 0)
    let v = k.view(of: [0, 0, -2], normal: [0, 0, 1], worldToCamera: matrix_identity_float4x4)
    #expect(v?.color == [6, 0, 0])  // Pixel (2, 1) → Index 1·4 + 2
    #expect(v?.facing == 1)
    #expect(k.view(of: [0, 0, -1], normal: [0, 0, 1], worldToCamera: matrix_identity_float4x4) == nil)  // Tiefe passt nicht → verdeckt
    #expect(k.view(of: [0, 0, -2], normal: [0, 0, -1], worldToCamera: matrix_identity_float4x4) == nil)  // Rückseite
}

@Test func posenAbstand() {
    var b = matrix_identity_float4x4
    b.columns.3 = [0.3, 0, 0.4, 1]
    let r = apart(matrix_identity_float4x4, b)
    #expect(abs(r.meters - 0.5) < 1e-6 && r.radians < 1e-3)
}

@Test func rohbildWandertMitSeinemAnker() throws {
    let a = UUID(), lost = UUID()
    var anchor = matrix_identity_float4x4
    anchor.columns.3 = [1, 0, 2, 1]  // ARKit hat den Anker nachträglich verschoben
    var local = matrix_identity_float4x4
    local.columns.3 = [0, 1.5, 0, 1]
    let f = RawFrame(image: "0000.heic", depth: "0000.depth", confidence: nil, width: 1920, height: 1440,
                     depthWidth: 256, depthHeight: 192, intrinsics: matrix_identity_float3x3.floats, pose: local.floats)
    let out = worldFrames([(a, local, f), (lost, local, f)], anchorPoses: [a: anchor])
    #expect(out.count == 1)  // Anker verloren → Bild fällt weg statt an falscher Stelle zu landen
    #expect(Array(out[0].pose[12...14]) == [1, 1.5, 2])  // Spalte 3 = Kameraposition in der Welt
    let back = try JSONDecoder().decode([RawFrame].self, from: JSONEncoder().encode(out))
    #expect(back[0].pose == out[0].pose)
}

@Test func naherFrontalerBlickZaehltAmMeisten() {
    let best = viewScore(distance: 1, facing: 1, motion: 0)
    #expect(best > 10 * viewScore(distance: 1, facing: 0.5, motion: 0))  // schräg (60°) fast ohne Gewicht
    #expect(best > 3 * viewScore(distance: 2, facing: 1, motion: 0))     // doppelter Abstand: ¼
    #expect(best > viewScore(distance: 1, facing: 1, motion: 0.4))       // verwackelt
    #expect(viewScore(distance: 3.5, facing: 0.1, motion: 0.5) >= 0)
}
