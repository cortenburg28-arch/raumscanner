// Färbt das LiDAR-Netz eines Scans auf dem Mac neu ein: Netz fein unterteilen, dann jede Ecke aus den vollen
// Kamerabildern (1920×1440) der Rohdaten färben – mit denselben ARKit-Posen und demselben Code wie die App.
// Übersetzen (aus dem Projektordner):
//   swiftc -O -module-name Raumscanner Werkzeuge/neufaerben/main.swift Raumscanner/ColorMesh.swift Raumscanner/PointCloud.swift \
//          Raumscanner/Keyframe.swift -o /tmp/neufaerben
// Aufruf: neufaerben <Rohdaten-Ordner> <Scan-Ordner> [Kantenlänge in mm, Standard 6] [Posen-Datei, Standard frames.json]
// Schreibt <Scan-Ordner>/echtmodell-mac.ply und .scn; mit frames-<x>.json echtmodell-<x>.* (apple aus apple-posen.py, icp aus fusion.py)
import CoreGraphics
import Foundation
import ImageIO
import SceneKit
import simd

struct Frame: Decodable {
    let image: String, depth: String
    let width: Int, height: Int, depthWidth: Int, depthHeight: Int
    let intrinsics: [Float], pose: [Float]
}

let args = CommandLine.arguments
guard args.count >= 3 else { print("Aufruf: neufaerben <Rohdaten-Ordner> <Scan-Ordner> [mm]"); exit(1) }
let raw = URL(fileURLWithPath: args[1]), scan = URL(fileURLWithPath: args[2])
let edge = Float(args.count > 3 ? Double(args[3])! : 6) / 1000
let posesFile = args.count > 4 ? args[4] : "frames.json"
let outName = posesFile == "frames.json" ? "echtmodell-mac" : "echtmodell-" + posesFile.replacingOccurrences(of: "frames-", with: "").replacingOccurrences(of: ".json", with: "")
let start = Date()
func log(_ s: String) { print(String(format: "%5.1f s  ", Date().timeIntervalSince(start)) + s) }

/// Liest das binäre PLY, das die App schreibt (float xyz, uchar rgb, Flächen als uchar-Anzahl + uint-Indizes).
func readMesh(_ url: URL) throws -> ColorMesh {
    let d = try Data(contentsOf: url)
    let end = d.range(of: Data("end_header\n".utf8))!
    let header = String(decoding: d[..<end.lowerBound], as: UTF8.self).split(separator: "\n")
    func count(_ e: String) -> Int { Int(header.first { $0.hasPrefix("element \(e) ") }!.split(separator: " ")[2])! }
    let nv = count("vertex"), nf = count("face")
    var m = ColorMesh()
    d.withUnsafeBytes { b in
        var o = end.upperBound
        for _ in 0..<nv {
            m.vertices.append(SIMD3(b.loadUnaligned(fromByteOffset: o, as: Float.self), b.loadUnaligned(fromByteOffset: o + 4, as: Float.self),
                                    b.loadUnaligned(fromByteOffset: o + 8, as: Float.self)))
            o += 15
        }
        for _ in 0..<nf {
            precondition(b[o] == 3, "nur Dreiecke erwartet")
            for k in 0..<3 { m.faces.append(b.loadUnaligned(fromByteOffset: o + 1 + 4 * k, as: UInt32.self)) }
            o += 13
        }
    }
    return m
}

func keyframe(_ f: Frame) -> Keyframe? {
    guard let src = CGImageSourceCreateWithURL(raw.appending(path: f.image) as CFURL, nil),
          let img = CGImageSourceCreateImageAtIndex(src, 0, nil) else { return nil }
    let w = img.width, h = img.height
    var rgba = [UInt8](repeating: 0, count: w * h * 4)
    let ctx = CGContext(data: &rgba, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w * 4,
                        space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)!
    ctx.draw(img, in: CGRect(x: 0, y: 0, width: w, height: h))
    let rgb = (0..<w * h).map { SIMD3(rgba[$0 * 4], rgba[$0 * 4 + 1], rgba[$0 * 4 + 2]) }
    let depth = try! Data(contentsOf: raw.appending(path: f.depth)).withUnsafeBytes { Array($0.bindMemory(to: Float.self)) }
    let K = f.intrinsics, P = f.pose
    return Keyframe(pose: simd_float4x4(SIMD4(P[0...3]), SIMD4(P[4...7]), SIMD4(P[8...11]), SIMD4(P[12...15])),
                    intrinsics: simd_float3x3(SIMD3(K[0...2]), SIMD3(K[3...5]), SIMD3(K[6...8])),
                    width: w, height: h, rgb: rgb, depthWidth: f.depthWidth, depthHeight: f.depthHeight, depth: depth,
                    motion: 0)  // shortcut: Drehgeschwindigkeit steht nicht in frames.json; ruhig war die Kamera beim Keyframe ohnehin
}

let frames = try JSONDecoder().decode([Frame].self, from: Data(contentsOf: raw.appending(path: posesFile)))
var mesh = try readMesh(scan.appending(path: "echtmodell.ply"))
log("Netz: \(mesh.vertices.count) Ecken, \(mesh.faces.count / 3) Dreiecke")
mesh = mesh.refined(maxEdge: edge, passes: 6)
log("Unterteilt auf \(Int(edge * 1000)) mm: \(mesh.vertices.count) Ecken, \(mesh.faces.count / 3) Dreiecke")
let keyframes = frames.compactMap(keyframe)
log("\(keyframes.count) volle Bilder geladen")
mesh.paint(from: PointCloud(), keyframes: keyframes)
log("Eingefärbt")

try mesh.ply().write(to: scan.appending(path: outName + ".ply"))
let cols = mesh.colors.map { SIMD3<Float>($0) / 255 }
let colorSource = SCNGeometrySource(data: cols.withUnsafeBufferPointer { Data(buffer: $0) }, semantic: .color, vectorCount: cols.count,
                                    usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0,
                                    dataStride: MemoryLayout<SIMD3<Float>>.stride)
let g = SCNGeometry(sources: [SCNGeometrySource(vertices: mesh.vertices.map { SCNVector3($0.x, $0.y, $0.z) }), colorSource],
                    elements: [SCNGeometryElement(indices: mesh.faces, primitiveType: .triangles)])
g.firstMaterial?.lightingModel = .constant
let scene = SCNScene()
scene.rootNode.addChildNode(SCNNode(geometry: g))
scene.write(to: scan.appending(path: outName + ".scn"), options: nil, delegate: nil, progressHandler: nil)
log("Gespeichert: \(outName).ply / .scn")
