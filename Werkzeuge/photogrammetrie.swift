// Baut aus einem Rohdaten-Ordner der App mit Apples PhotogrammetrySession (RealityKit, nur Mac, keine Cloud) ein texturiertes Modell.
// Übersetzen: swiftc -O Werkzeuge/photogrammetrie.swift -o /tmp/photogrammetrie
// Aufruf:     photogrammetrie <Rohdaten-Ordner> <Ausgabe.usdz> [preview|reduced|medium|full|raw]
// Schreibt zusätzlich <Ausgabe>.posen.json: die von Apple selbst berechneten Kameraposen (Bild-Nr → 16 Zahlen spaltenweise),
// zum Vergleich mit den ARKit-Posen in frames.json.
import CoreImage
import CoreVideo
import Foundation
import RealityKit

struct RawFrame: Decodable {
    let image: String, depth: String
    let depthWidth: Int, depthHeight: Int
}

let args = CommandLine.arguments
guard args.count >= 3 else { print("Aufruf: photogrammetrie <Rohdaten-Ordner> <Ausgabe.usdz> [Detail]"); exit(1) }
let raw = URL(fileURLWithPath: args[1]), out = URL(fileURLWithPath: args[2])
let detail = args.count > 3 ? PhotogrammetrySession.Request.Detail(rawValue: ["preview", "reduced", "medium", "full", "raw"].firstIndex(of: args[3]) ?? 2)! : .medium
let frames = try JSONDecoder().decode([RawFrame].self, from: Data(contentsOf: raw.appending(path: "frames.json")))
let ci = CIContext()

func pixelBuffer(_ w: Int, _ h: Int, _ format: OSType) -> CVPixelBuffer {
    var b: CVPixelBuffer?
    CVPixelBufferCreate(nil, w, h, format, [kCVPixelBufferIOSurfacePropertiesKey: [:]] as CFDictionary, &b)
    return b!
}

func sample(_ i: Int) -> PhotogrammetrySample? {
    let f = frames[i]
    guard let img = CIImage(contentsOf: raw.appending(path: f.image)) else { return nil }
    let rgb = pixelBuffer(Int(img.extent.width), Int(img.extent.height), kCVPixelFormatType_32BGRA)
    ci.render(img, to: rgb)
    var s = PhotogrammetrySample(id: i, image: rgb)
    // LiDAR-Tiefe in Metern: gibt dem Modell den echten Maßstab.
    let depth = pixelBuffer(f.depthWidth, f.depthHeight, kCVPixelFormatType_DepthFloat32)
    guard let bytes = try? Data(contentsOf: raw.appending(path: f.depth)), bytes.count == f.depthWidth * f.depthHeight * 4 else { return s }
    CVPixelBufferLockBaseAddress(depth, [])
    let base = CVPixelBufferGetBaseAddress(depth)!, row = CVPixelBufferGetBytesPerRow(depth)
    bytes.withUnsafeBytes { src in
        for y in 0..<f.depthHeight { memcpy(base + y * row, src.baseAddress! + y * f.depthWidth * 4, f.depthWidth * 4) }
    }
    CVPixelBufferUnlockBaseAddress(depth, [])
    s.depthDataMap = depth
    return s
}

var config = PhotogrammetrySession.Configuration()
config.sampleOrdering = .sequential   // Bilder kommen der Reihe nach aus einem Video-artigen Gang durch den Raum
config.featureSensitivity = .high     // glatte Wände haben wenig Merkmale
config.isObjectMaskingEnabled = false // ein Raum, kein Gegenstand vor Hintergrund
config.ignoreBoundingBox = true

let session = try PhotogrammetrySession(input: (0..<frames.count).lazy.compactMap(sample), configuration: config)
let start = Date()
try session.process(requests: [.poses, .modelFile(url: out, detail: detail)])

for try await output in session.outputs {
    switch output {
    case .requestProgress(_, let p): print(String(format: "\r%3.0f %%", p * 100), terminator: ""); fflush(stdout)
    case .requestComplete(_, .poses(let poses)):
        let m = poses.posesBySample.mapValues { p in let c = p.transform.matrix.columns; return [c.0, c.1, c.2, c.3].flatMap { [$0.x, $0.y, $0.z, $0.w] } }
        try JSONEncoder().encode(m).write(to: out.deletingPathExtension().appendingPathExtension("posen.json"))
        print("\nPosen: \(poses.posesBySample.count) von \(frames.count) Bildern eingeordnet")
    case .requestComplete(_, .modelFile(let url)): print("\nModell: \(url.path)")
    case .requestError(_, let e): print("\nFehler: \(e)")
    case .invalidSample(let id, let reason): print("\nBild \(id) verworfen: \(reason)")
    case .skippedSample(let id): print("\nBild \(id) übersprungen")
    case .processingComplete: print(String(format: "Fertig nach %.0f s", Date().timeIntervalSince(start))); exit(0)
    default: break
    }
}
