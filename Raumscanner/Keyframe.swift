import Foundation
import simd

/// Ein scharfes, verkleinertes Kamerabild mit Pose und LiDAR-Tiefe. Die Netzecken holen ihre Farbe direkt hieraus
/// statt aus der 1-cm-Punktwolke: kein 1,5-cm-Versatz, kein Raster, schärfere Poster.
struct Keyframe: Sendable {
    static let maxCount = 150  // ca. 0,9 MB pro Bild

    var pose: simd_float4x4        // Kamera → Welt (während der Aufnahme: Kamera → Anker)
    let intrinsics: simd_float3x3  // passend zu width × height
    let width: Int, height: Int
    let rgb: [SIMD3<UInt8>]
    let depthWidth: Int, depthHeight: Int
    let depth: [Float]             // für den Sichtbarkeitstest: steht etwas zwischen Kamera und Ecke?
    let motion: Float              // Drehgeschwindigkeit beim Aufnehmen in rad/s

    func moved(by t: simd_float4x4) -> Keyframe { var k = self; k.pose = t * pose; return k }

    /// Was dieses Bild über Punkt p (Flächennormale n) weiß; nil, wenn p außerhalb liegt, verdeckt ist oder von hinten gesehen wird.
    /// worldToCamera = pose.inverse, einmal pro Bild vorberechnet.
    func view(of p: SIMD3<Float>, normal n: SIMD3<Float>, worldToCamera: simd_float4x4)
        -> (color: SIMD3<UInt8>, distance: Float, facing: Float)? {
        let c = worldToCamera * SIMD4(p, 1)
        let z = -c.z  // Kamera schaut entlang -z
        guard z > 0.1 else { return nil }
        let K = intrinsics
        let u = K[0][0] * c.x / z + K[2][0], v = K[2][1] - K[1][1] * c.y / z  // Umkehrung von unproject()
        guard u >= 0, v >= 0, u < Float(width), v < Float(height) else { return nil }
        let du = min(Int(u * Float(depthWidth) / Float(width)), depthWidth - 1)
        let dv = min(Int(v * Float(depthHeight) / Float(height)), depthHeight - 1)
        let d = depth[dv * depthWidth + du]
        guard d > 0, abs(d - z) < 0.04 + 0.02 * z else { return nil }  // davor steht etwas anderes
        let cam = SIMD3(pose.columns.3.x, pose.columns.3.y, pose.columns.3.z)
        let facing = simd_dot(n, simd_normalize(cam - p))
        guard facing > 0.1 else { return nil }
        return (rgb[Int(v) * width + Int(u)], z, facing)
    }
}

/// Wie sehr ein Blick auf eine Netzecke zählt, wenn mehrere Keyframes sie sehen. Die Farbe der Ecke ist der
/// mit diesem Wert gewichtete Mittelwert aller Blicke (0 = Blick ignorieren).
/// - distance: Abstand Kamera–Ecke in Metern (typisch 0,5–3,5)
/// - facing: cos des Winkels zwischen Flächennormale und Blickrichtung (1 = frontal, 0,1 = sehr schräg)
/// - motion: Drehgeschwindigkeit der Kamera beim Aufnehmen in rad/s (hoch = Bewegungsunschärfe)
func viewScore(distance: Float, facing: Float, motion: Float) -> Float {
    // Praktisch „nur der beste Blick zählt“: Mitteln mehrerer leicht versetzter Blicke (Posenfehler 1–3 cm) verschmiert.
    // Gemessen am Raum-Scan 2026-12-07: ×1 (Mittel) → +20…200 % Schärfe; sichtbare Kanten, wo der beste Blick wechselt, nehmen wir in Kauf.
    // Grundwert facing⁴/d²/(1 + motion/0.2), hoch 8. shortcut: sehr schlechte Blicke können auf 0 unterlaufen; sieht eine Ecke nur
    // solche, füllt paint() sie von Nachbarn. Weichere Übergänge an Nahtstellen bräuchten echtes Überblenden (Texturatlas).
    pow(facing, 32) / pow(distance, 16) / pow(1 + motion / 0.2, 8)
}

/// Ein Rohbild für die Auswertung auf dem Mac; alle zusammen stehen in frames.json im Ordner Documents/Rohdaten/<Zeit>/.
/// Volles Kamerabild als HEIC, LiDAR-Tiefe (Float32, Meter) und Sicherheit (UInt8, 0–2) als rohe Bytes, Zeile für Zeile.
/// pose: Kamera → Welt, 16 Zahlen spaltenweise, Kamera schaut entlang -z, y nach oben (ARKit), gleiche Welt wie echtmodell.ply.
/// intrinsics: 9 Zahlen spaltenweise, in Pixeln des Vollbilds.
struct RawFrame: Codable, Sendable {
    let image: String, depth: String, confidence: String?
    let width: Int, height: Int, depthWidth: Int, depthHeight: Int
    let intrinsics: [Float]
    var pose: [Float]
}

/// Rohbilder mit den Ankerlagen vom Ende des Scans in Weltkoordinaten (wie result() bei den Keyframes).
func worldFrames(_ raw: [(anchor: UUID, local: simd_float4x4, frame: RawFrame)], anchorPoses: [UUID: simd_float4x4]) -> [RawFrame] {
    raw.compactMap { r in anchorPoses[r.anchor].map { var f = r.frame; f.pose = ($0 * r.local).floats; return f } }
}

extension simd_float4x4 {
    var floats: [Float] { [columns.0, columns.1, columns.2, columns.3].flatMap { [$0.x, $0.y, $0.z, $0.w] } }
}
extension simd_float3x3 {
    var floats: [Float] { [columns.0, columns.1, columns.2].flatMap { [$0.x, $0.y, $0.z] } }
}
