import ARKit
import SceneKit

/// Was aus einem ARFrame gebraucht wird, um ihn im Hintergrund zu verarbeiten.
/// Die Puffer werden nur gelesen; der Controller hält immer höchstens ein Sample fest.
struct FrameSample: @unchecked Sendable {
    let depthMap: CVPixelBuffer
    let confidenceMap: CVPixelBuffer?
    let image: CVPixelBuffer
    let intrinsics: simd_float3x3
    let transform: simd_float4x4
    let motion: Float  // Drehgeschwindigkeit der Kamera in rad/s (für die Wahl scharfer Keyframes)

    init?(_ frame: ARFrame, motion: Float) {
        guard let depth = frame.sceneDepth ?? frame.smoothedSceneDepth else { return nil }
        depthMap = depth.depthMap
        confidenceMap = depth.confidenceMap
        image = frame.capturedImage
        intrinsics = frame.camera.intrinsics
        transform = frame.camera.transform
        self.motion = motion
    }
}

/// Baut die Punktwolke abseits des Main-Threads.
/// Gegen Drift: Punkte und Keyframes liegen in Stücken, jedes relativ zu einem eigenen ARAnchor. ARKit verschiebt
/// seine Anker, wenn es die Karte korrigiert (Schleifenschluss); am Ende rechnet result() mit den Ankerlagen von dann
/// in Weltkoordinaten um. Vorher klebten alte Punkte an der falschen Stelle → Wände in 2–3 versetzten Schichten.
actor CloudBuilder {
    struct Update: @unchecked Sendable {
        let count: Int
        let lo: SIMD3<Float>, hi: SIMD3<Float>
        let preview: SCNGeometry?
    }

    private var chunks: [UUID: PointCloud] = [:]
    private var keyframes: [(anchor: UUID, frame: Keyframe)] = []
    private var preview = PointCloud(voxel: 0.03)  // grob, nur für die Mini-Vorschau
    private var count = 0
    // Rohdaten für den Mac: jedes Keyframe zusätzlich in voller Auflösung auf die Platte (nicht in den Speicher).
    private let rawFolder: URL?
    private var rawFrames: [(anchor: UUID, local: simd_float4x4, frame: RawFrame)] = []
    private let ciContext = CIContext()

    init(rawFolder: URL? = nil) { self.rawFolder = rawFolder }

    func add(_ sample: FrameSample, anchor: UUID, anchorPose: simd_float4x4, keyframe: Bool, raw: Bool, makePreview: Bool) -> Update {
        let local = anchorPose.inverse * sample.transform  // Kamera → Anker
        let before = chunks[anchor]?.points.count ?? 0
        chunks[anchor, default: PointCloud()].add(sample, pose: local)
        count += chunks[anchor]!.points.count - before
        preview.add(sample, pose: sample.transform, step: 8)
        if keyframe, keyframes.count < Keyframe.maxCount { keyframes.append((anchor, Keyframe(sample, pose: local))) }
        if raw { saveRaw(sample, local: local, anchor: anchor) }
        // Decke (über Boden + 1,8 m) weglassen, sonst sieht man in der Draufsicht nichts.
        let geo = makePreview && !preview.points.isEmpty ? preview.geometry(maxY: preview.lo.y + 1.8) : nil
        return Update(count: count, lo: preview.lo, hi: preview.hi, preview: geo)
    }

    /// Alle Stücke mit den aktuellen Ankerlagen in Weltkoordinaten; Würfel, die nur ein einziges Mal gesehen wurden, fallen weg.
    func result(anchorPoses: [UUID: simd_float4x4]) -> (PointCloud, [Keyframe]) {
        var cloud = PointCloud()
        for (id, chunk) in chunks { if let t = anchorPoses[id] { cloud.add(chunk, transform: t) } }
        let frames = keyframes.compactMap { k in anchorPoses[k.anchor].map { k.frame.moved(by: $0) } }
        if let rawFolder, !rawFrames.isEmpty {
            try? JSONEncoder().encode(worldFrames(rawFrames, anchorPoses: anchorPoses)).write(to: rawFolder.appending(path: "frames.json"))
        }
        return (cloud.pruned(minHits: 2), frames)
    }

    private func saveRaw(_ s: FrameSample, local: simd_float4x4, anchor: UUID) {
        guard let rawFolder, let srgb = CGColorSpace(name: CGColorSpace.sRGB),
              let heic = ciContext.heifRepresentation(of: CIImage(cvPixelBuffer: s.image), format: .RGBA8, colorSpace: srgb)
        else { return }
        let name = String(format: "%04d", rawFrames.count)
        do {
            try heic.write(to: rawFolder.appending(path: name + ".heic"))
            try packed(s.depthMap, bytesPerPixel: 4).write(to: rawFolder.appending(path: name + ".depth"))
            if let c = s.confidenceMap { try packed(c, bytesPerPixel: 1).write(to: rawFolder.appending(path: name + ".conf")) }
        } catch { return }
        rawFrames.append((anchor, local, RawFrame(
            image: name + ".heic", depth: name + ".depth", confidence: s.confidenceMap == nil ? nil : name + ".conf",
            width: CVPixelBufferGetWidth(s.image), height: CVPixelBufferGetHeight(s.image),
            depthWidth: CVPixelBufferGetWidth(s.depthMap), depthHeight: CVPixelBufferGetHeight(s.depthMap),
            intrinsics: s.intrinsics.floats, pose: local.floats)))
    }
}

/// Pixel ohne das Zeilen-Polster von CVPixelBuffer, dicht hintereinander.
private func packed(_ b: CVPixelBuffer, bytesPerPixel: Int) -> Data {
    CVPixelBufferLockBaseAddress(b, .readOnly)
    defer { CVPixelBufferUnlockBaseAddress(b, .readOnly) }
    guard let base = CVPixelBufferGetBaseAddress(b) else { return Data() }
    let w = CVPixelBufferGetWidth(b) * bytesPerPixel, row = CVPixelBufferGetBytesPerRow(b)
    var d = Data(capacity: w * CVPixelBufferGetHeight(b))
    for y in 0..<CVPixelBufferGetHeight(b) { d.append(base.advanced(by: y * row).assumingMemoryBound(to: UInt8.self), count: w) }
    return d
}

extension Keyframe {
    /// Verkleinertes RGB-Bild (jedes 4. Pixel) und die LiDAR-Tiefe für den Sichtbarkeitstest.
    init(_ s: FrameSample, pose: simd_float4x4, shrink: Int = 4) {
        [s.depthMap, s.image].forEach { CVPixelBufferLockBaseAddress($0, .readOnly) }
        defer { [s.depthMap, s.image].forEach { CVPixelBufferUnlockBaseAddress($0, .readOnly) } }
        let iw = CVPixelBufferGetWidth(s.image), ih = CVPixelBufferGetHeight(s.image)
        let w = iw / shrink, h = ih / shrink
        var rgbPixels = [SIMD3<UInt8>](repeating: .zero, count: w * h)
        if let yBase = CVPixelBufferGetBaseAddressOfPlane(s.image, 0), let cBase = CVPixelBufferGetBaseAddressOfPlane(s.image, 1) {
            let yRow = CVPixelBufferGetBytesPerRowOfPlane(s.image, 0), cRow = CVPixelBufferGetBytesPerRowOfPlane(s.image, 1)
            for y in 0..<h { for x in 0..<w {
                let ix = x * shrink + shrink / 2, iy = y * shrink + shrink / 2, c = (iy / 2) * cRow + (ix / 2) * 2
                rgbPixels[y * w + x] = Raumscanner.rgb(y: yBase.load(fromByteOffset: iy * yRow + ix, as: UInt8.self),
                                           cb: cBase.load(fromByteOffset: c, as: UInt8.self),
                                           cr: cBase.load(fromByteOffset: c + 1, as: UInt8.self))
            } }
        }
        let dw = CVPixelBufferGetWidth(s.depthMap), dh = CVPixelBufferGetHeight(s.depthMap), dRow = CVPixelBufferGetBytesPerRow(s.depthMap)
        var depth = [Float](repeating: 0, count: dw * dh)
        if let dBase = CVPixelBufferGetBaseAddress(s.depthMap) {
            for v in 0..<dh { for u in 0..<dw { depth[v * dw + u] = dBase.load(fromByteOffset: v * dRow + u * 4, as: Float32.self) } }
        }
        var K = s.intrinsics  // Bildgröße / shrink → Brennweite und Bildmitte genauso
        K[0][0] /= Float(shrink); K[1][1] /= Float(shrink); K[2][0] /= Float(shrink); K[2][1] /= Float(shrink)
        self.init(pose: pose, intrinsics: K, width: w, height: h, rgb: rgbPixels,
                  depthWidth: dw, depthHeight: dh, depth: depth, motion: s.motion)
    }
}

extension PointCloud {
    /// Nimmt jedes step-te Tiefenpixel mit hoher Sicherheit, rechnet es mit pose (Kamera → Ziel-Koordinaten) zurück
    /// und färbt es mit dem Kamerabild. Nahe Blicke zählen beim Farbmittel mehr (schärfer, mehr Pixel pro Fläche).
    /// Verworfen: weiter als 3,5 m (Rauschen wächst mit dem Abstand) und Pixel an Tiefenkanten – dort mischt
    /// das LiDAR Vorder- und Hintergrund und erzeugt Punkte, die frei im Raum schweben.
    mutating func add(_ s: FrameSample, pose: simd_float4x4, step: Int = 2) {
        let buffers = [s.depthMap, s.image] + (s.confidenceMap.map { [$0] } ?? [])
        buffers.forEach { CVPixelBufferLockBaseAddress($0, .readOnly) }
        defer { buffers.forEach { CVPixelBufferUnlockBaseAddress($0, .readOnly) } }

        guard let dBase = CVPixelBufferGetBaseAddress(s.depthMap),
              let yBase = CVPixelBufferGetBaseAddressOfPlane(s.image, 0),
              let cBase = CVPixelBufferGetBaseAddressOfPlane(s.image, 1) else { return }
        let dw = CVPixelBufferGetWidth(s.depthMap), dh = CVPixelBufferGetHeight(s.depthMap)
        let dRow = CVPixelBufferGetBytesPerRow(s.depthMap)
        let iw = CVPixelBufferGetWidth(s.image), ih = CVPixelBufferGetHeight(s.image)
        let yRow = CVPixelBufferGetBytesPerRowOfPlane(s.image, 0), cRow = CVPixelBufferGetBytesPerRowOfPlane(s.image, 1)
        let conf = s.confidenceMap.flatMap { m in CVPixelBufferGetBaseAddress(m).map { ($0, CVPixelBufferGetBytesPerRow(m)) } }
        let sx = Float(iw) / Float(dw), sy = Float(ih) / Float(dh)
        func depth(_ u: Int, _ v: Int) -> Float { dBase.load(fromByteOffset: v * dRow + u * 4, as: Float32.self) }

        for v in stride(from: 1, to: dh - 1, by: step) {
            for u in stride(from: 1, to: dw - 1, by: step) {
                if let (cb, row) = conf, cb.load(fromByteOffset: v * row + u, as: UInt8.self) < UInt8(ARConfidenceLevel.high.rawValue) { continue }
                let d = depth(u, v)
                guard d > 0.2, d < 3.5 else { continue }
                let jump = max(abs(depth(u - 1, v) - d), abs(depth(u + 1, v) - d), abs(depth(u, v - 1) - d), abs(depth(u, v + 1) - d))
                guard jump < 0.03 * d else { continue }
                let px = SIMD2((Float(u) + 0.5) * sx, (Float(v) + 0.5) * sy)
                let ix = min(Int(px.x), iw - 1), iy = min(Int(px.y), ih - 1)
                let c = (iy / 2) * cRow + (ix / 2) * 2
                let color = rgb(y: yBase.load(fromByteOffset: iy * yRow + ix, as: UInt8.self),
                                cb: cBase.load(fromByteOffset: c, as: UInt8.self),
                                cr: cBase.load(fromByteOffset: c + 1, as: UInt8.self))
                add(unproject(pixel: px, depth: d, intrinsics: s.intrinsics, cameraTransform: pose),
                    color: color, weight: 1 / (d * d))
            }
        }
    }

    /// SceneKit-Geometrie aus (höchstens maxPoints) Punkten; maxY schneidet z. B. die Decke für die Draufsicht weg.
    /// pointSize ist in Metern (Weltgröße), maxRadius begrenzt die Punkte auf dem Schirm (Pixel).
    func geometry(maxPoints: Int = .max, maxY: Float = .infinity, pointSize: CGFloat = 3, maxRadius: CGFloat = 6) -> SCNGeometry {
        let step = max(1, points.count / max(maxPoints, 1))
        let idx = stride(from: 0, to: points.count, by: step).filter { points[$0].y <= maxY }
        let verts = idx.map { SCNVector3(points[$0].x, points[$0].y, points[$0].z) }
        let cols = idx.map { SIMD3<Float>(color(at: $0)) / 255 }
        let colorData = cols.withUnsafeBufferPointer { Data(buffer: $0) }
        let colorSource = SCNGeometrySource(data: colorData, semantic: .color, vectorCount: cols.count,
                                            usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4,
                                            dataOffset: 0, dataStride: MemoryLayout<SIMD3<Float>>.stride)
        let element = SCNGeometryElement(indices: Array(0..<UInt32(verts.count)), primitiveType: .point)
        element.pointSize = pointSize
        element.minimumPointScreenSpaceRadius = 1
        element.maximumPointScreenSpaceRadius = maxRadius
        let g = SCNGeometry(sources: [SCNGeometrySource(vertices: verts), colorSource], elements: [element])
        g.firstMaterial?.lightingModel = .constant
        return g
    }
}

extension ColorMesh {
    /// Legt alle LiDAR-Netzstücke von ARKit in Weltkoordinaten zusammen (noch ohne Farbe).
    init(_ anchors: [ARMeshAnchor]) {
        for a in anchors {
            let g = a.geometry, base = UInt32(vertices.count)
            let v = g.vertices, vp = v.buffer.contents() + v.offset
            for i in 0..<v.count {
                let p = vp + v.stride * i  // dicht gepackte float3, nicht SIMD3 (das wäre 16 Byte)
                let w = a.transform * SIMD4(p.load(as: Float.self), p.load(fromByteOffset: 4, as: Float.self),
                                            p.load(fromByteOffset: 8, as: Float.self), 1)
                vertices.append(SIMD3(w.x, w.y, w.z))
            }
            let f = g.faces, fp = f.buffer.contents()
            for i in 0..<f.count * f.indexCountPerPrimitive {
                let idx = f.bytesPerIndex == 2 ? UInt32(fp.load(fromByteOffset: i * 2, as: UInt16.self))
                                               : fp.load(fromByteOffset: i * 4, as: UInt32.self)
                faces.append(base + idx)
            }
        }
    }

    /// SceneKit-Geometrie mit Eckfarben; ohne Licht, die Kamerafarben enthalten es schon.
    func geometry() -> SCNGeometry {
        let cols = colors.map { SIMD3<Float>($0) / 255 }
        let colorSource = SCNGeometrySource(data: cols.withUnsafeBufferPointer { Data(buffer: $0) }, semantic: .color,
                                            vectorCount: cols.count, usesFloatComponents: true, componentsPerVector: 3,
                                            bytesPerComponent: 4, dataOffset: 0, dataStride: MemoryLayout<SIMD3<Float>>.stride)
        let element = SCNGeometryElement(indices: faces, primitiveType: .triangles)
        let g = SCNGeometry(sources: [SCNGeometrySource(vertices: vertices.map { SCNVector3($0.x, $0.y, $0.z) }), colorSource],
                            elements: [element])
        g.firstMaterial?.lightingModel = .constant  // Rückseiten bleiben unsichtbar: von außen sieht man in den Raum hinein
        return g
    }
}
