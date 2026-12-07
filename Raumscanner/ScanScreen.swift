import ARKit
import RoomPlan
import SceneKit
import SwiftUI

/// Steuert RoomCaptureView. Mehrere Räume: AR-Sitzung läuft zwischen den Räumen weiter,
/// damit alle im selben Koordinatensystem liegen und StructureBuilder sie zusammensetzen kann.
/// Nebenbei liest ein Timer Kamerabild + LiDAR-Tiefe für Farbmodell, Führung und Vorschau.
@MainActor
final class ScanController: NSObject, ObservableObject, @preconcurrency RoomCaptureViewDelegate, @preconcurrency NSCoding {
    let arSession = ARSession()
    lazy var captureView = RoomCaptureView(frame: .zero, arSession: arSession)
    @Published private(set) var busy = false
    @Published private(set) var rooms: [CapturedRoom] = []
    @Published private(set) var failed = false
    @Published private(set) var guide = CoverageGuide()
    @Published private(set) var pointCount = 0
    // shortcut: Rohdaten liegen getrennt vom Scan in Documents/Rohdaten/<Zeit>/ und werden beim Löschen des Scans nicht
    // mit gelöscht; in den Scan-Ordner verschieben, sobald die Mac-Auswertung fest eingeplant ist.
    private let rawFolder: URL? = {
        let dir = URL.documentsDirectory.appending(path: "Rohdaten/" + Date.now.ISO8601Format().replacingOccurrences(of: ":", with: "-"))
        return (try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)) == nil ? nil : dir
    }()
    private lazy var builder = CloudBuilder(rawFolder: rawFolder)
    private var sampling = false  // höchstens ein Bild gleichzeitig in Arbeit, sonst gehen ARKit die Puffer aus
    private var mesh = ColorMesh()
    var onFinish: ([CapturedRoom], PointCloud, ColorMesh, [Keyframe]) -> Void = { _, _, _, _ in }

    // Gegen Drift: alle 0,5 m / 30° ein eigener Anker; ARKit korrigiert dessen Lage später, die Punkte wandern mit.
    private var anchorPoses: [UUID: simd_float4x4] = [:]
    private var currentAnchor: UUID?
    private var meshAnchors: [UUID: ARMeshAnchor] = [:]  // über alle Räume, falls RoomPlan beim nächsten Raum das Netz verwirft
    private var lastPose = matrix_identity_float4x4, lastTime: TimeInterval = 0
    private var lastKeyframePose: simd_float4x4?
    private var lastRawPose: simd_float4x4?

    // Mini-Vorschau: Punktwolke von schräg oben, roter Punkt = ich.
    let previewScene = SCNScene()
    let previewCamera = SCNNode()
    private let cloudNode = SCNNode()
    private let userNode = SCNNode(geometry: SCNSphere(radius: 0.12))

    private var timer: Timer?
    private var tick = 0
    private var nextRoom = false
    private var cancelled = false
    private var extrasOn = false  // LiDAR-Netz + Tiefe in RoomPlans Konfiguration ergänzt (pro Raum)

    override init() {
        super.init()
        captureView.delegate = self
        previewCamera.camera = SCNCamera()
        previewCamera.camera?.zFar = 200
        userNode.geometry?.firstMaterial?.diffuse.contents = UIColor.systemRed
        userNode.geometry?.firstMaterial?.lightingModel = .constant
        [previewCamera, cloudNode, userNode].forEach(previewScene.rootNode.addChildNode)
        previewScene.background.contents = UIColor.black
    }

    required init?(coder: NSCoder) { nil }  // RoomCaptureViewDelegate verlangt NSCoding, gebraucht wird es nicht.
    func encode(with coder: NSCoder) {}

    func start() {
        guide = CoverageGuide()  // Führung pro Raum neu, Punktwolke bleibt
        extrasOn = false
        captureView.captureSession.run(configuration: RoomCaptureSession.Configuration())
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: 0.2, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.onTick() }
        }
    }

    func finish(nextRoom: Bool) {
        self.nextRoom = nextRoom
        busy = true
        if !nextRoom {
            timer?.invalidate()
            // Netz und Ankerlagen gehören zur AR-Sitzung; vor dem Anhalten abgreifen.
            if let frame = arSession.currentFrame { readAnchors(frame) }
            mesh = ColorMesh(Array(meshAnchors.values))
        }
        captureView.captureSession.stop(pauseARSession: !nextRoom)
    }

    func cancel() {
        cancelled = true
        timer?.invalidate()
        if let rawFolder { try? FileManager.default.removeItem(at: rawFolder) }
        captureView.captureSession.stop()
    }

    private func onTick() {
        tick += 1
        guard !busy, let frame = arSession.currentFrame, case .normal = frame.camera.trackingState else { return }
        if !extrasOn { enableMeshAndDepth() }
        let t = frame.camera.transform
        guide.update(forward: -SIMD3(t.columns.2.x, t.columns.2.y, t.columns.2.z))
        userNode.position = SCNVector3(t.columns.3.x, t.columns.3.y, t.columns.3.z)
        readAnchors(frame)

        // Schnelle Bewegung → Bewegungsunschärfe und ungenaue Pose: Bild auslassen. Gleiches Bild zweimal → auch.
        let dt = Float(frame.timestamp - lastTime)
        guard dt > 0 else { return }
        let step = apart(lastPose, t)
        let turn = step.radians / dt
        lastPose = t
        lastTime = frame.timestamp
        guard turn < 1, step.meters / dt < 0.5 else { return }

        if currentAnchor.flatMap({ anchorPoses[$0] }).map({ apart($0, t) }).map({ $0.meters > 0.5 || $0.radians > .pi / 6 }) ?? true {
            let anchor = ARAnchor(name: "scan", transform: t)
            arSession.add(anchor: anchor)
            anchorPoses[anchor.identifier] = t
            currentAnchor = anchor.identifier
        }
        guard let anchor = currentAnchor, let anchorPose = anchorPoses[anchor] else { return }

        if !sampling, let sample = FrameSample(frame, motion: turn) {  // jedes Bild (5/s); ist das letzte noch in Arbeit, fällt eins aus
            sampling = true
            let makePreview = tick.isMultiple(of: 6)  // Vorschau ca. alle 1,2 s neu
            // Keyframe für die Farbe: ruhige Kamera und 30 cm / 15° weg vom letzten
            let keyframe = turn < 0.5 && (lastKeyframePose.map { apart($0, t) }.map { $0.meters > 0.3 || $0.radians > .pi / 12 } ?? true)
            if keyframe { lastKeyframePose = t }
            // Rohbild für den Mac viel dichter (8 cm / 5°): Photogrammetrie braucht starke Überlappung zwischen Nachbarbildern.
            let raw = turn < 0.5 && (lastRawPose.map { apart($0, t) }.map { $0.meters > 0.08 || $0.radians > .pi / 36 } ?? true)
            if raw { lastRawPose = t }
            Task {
                let update = await builder.add(sample, anchor: anchor, anchorPose: anchorPose, keyframe: keyframe, raw: raw, makePreview: makePreview)
                pointCount = update.count
                if let preview = update.preview { showPreview(preview, lo: update.lo, hi: update.hi) }
                sampling = false
            }
        }
    }

    /// Aktuelle Lage unserer Anker (ARKit verschiebt sie bei Korrekturen) und neuestes LiDAR-Netz merken.
    private func readAnchors(_ frame: ARFrame) {
        for a in frame.anchors {
            if anchorPoses[a.identifier] != nil { anchorPoses[a.identifier] = a.transform }
            if let m = a as? ARMeshAnchor { meshAnchors[m.identifier] = m }
        }
    }

    /// shortcut: RoomPlan schaltet ARKits LiDAR-Netz und Tiefenbilder nicht sicher ein; wir ergänzen beides einmal pro Raum
    /// in seiner Konfiguration. Sollte das Scannen danach haken oder RoomPlan Fehler melden, hier zuerst nachsehen.
    private func enableMeshAndDepth() {
        extrasOn = true
        guard let config = arSession.configuration as? ARWorldTrackingConfiguration else { return }
        let needMesh = ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) && !config.sceneReconstruction.contains(.mesh)
        let needDepth = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) && !config.frameSemantics.contains(.sceneDepth)
        guard needMesh || needDepth else { return }
        if needMesh { config.sceneReconstruction = .mesh }
        if needDepth { config.frameSemantics.insert(.sceneDepth) }
        arSession.run(config)  // ohne Reset-Optionen: Tracking und bisheriges Netz bleiben erhalten
    }

    private func showPreview(_ geometry: SCNGeometry, lo: SIMD3<Float>, hi: SIMD3<Float>) {
        cloudNode.geometry = geometry
        let c = (lo + hi) / 2, e = max(hi.x - lo.x, hi.z - lo.z, 1)
        previewCamera.position = SCNVector3(c.x, lo.y + e * 1.3 + 1, c.z + e * 0.5)
        previewCamera.look(at: SCNVector3(c.x, lo.y, c.z))
    }

    // Rohdaten selbst verarbeiten statt Apples Ergebnisansicht zu zeigen.
    func captureView(shouldPresent roomDataForProcessing: CapturedRoomData, error: Error?) -> Bool {
        guard !cancelled else { return false }
        Task {
            do {
                rooms.append(try await RoomBuilder(options: [.beautifyObjects]).capturedRoom(from: roomDataForProcessing))
                failed = false
            } catch {
                failed = true
            }
            busy = false
            if nextRoom { start() } else {
                let (cloud, keyframes) = await builder.result(anchorPoses: anchorPoses)
                onFinish(rooms, cloud, mesh, keyframes)
            }
        }
        return false
    }
}

struct ScanScreen: View {
    var onFinish: ([CapturedRoom], PointCloud, ColorMesh, [Keyframe]) -> Void
    @Environment(\.dismiss) private var dismiss
    @StateObject private var controller = ScanController()

    var body: some View {
        CaptureViewRepresentable(view: controller.captureView)
            .ignoresSafeArea()
            .overlay(alignment: .top) {
                Text(status)
                    .font(.callout).padding(8)
                    .background(.ultraThinMaterial, in: Capsule())
                    .padding(.top, 8)
            }
            .overlay(alignment: .bottom) {
                VStack(spacing: 12) {
                    HStack(alignment: .bottom) {
                        SceneView(scene: controller.previewScene, pointOfView: controller.previewCamera)
                            .frame(width: 140, height: 140)
                            .clipShape(.rect(cornerRadius: 12))
                            .overlay(alignment: .bottomTrailing) {
                                Text("\(controller.pointCount / 1000)k").font(.caption2).foregroundStyle(.white).padding(4)
                            }
                            .accessibilityLabel("Vorschau des Modells")
                        Spacer()
                        GuideView(guide: controller.guide)
                    }
                    HStack {
                        Button("Abbrechen", role: .cancel) { controller.cancel(); dismiss() }
                        Spacer()
                        Group {
                            Button("Nächster Raum") { controller.finish(nextRoom: true) }
                            Button("Fertig") { controller.finish(nextRoom: false) }.bold()
                        }
                        .disabled(controller.busy)
                    }
                    .buttonStyle(.borderedProminent)
                }
                .padding()
            }
            .onAppear {
                controller.onFinish = { rooms, cloud, mesh, keyframes in dismiss(); onFinish(rooms, cloud, mesh, keyframes) }
                controller.start()
            }
    }

    private var status: String {
        if controller.busy { return "Wird berechnet …" }
        if controller.failed { return "Letzter Raum konnte nicht berechnet werden" }
        return controller.rooms.isEmpty ? "Langsam die Wände abfahren" : "\(controller.rooms.count) Raum/Räume fertig"
    }
}

/// Pfeil + Text, wohin die Kamera soll, und ein Ring mit den schon erfassten Richtungen (oben = Blickrichtung).
private struct GuideView: View {
    let guide: CoverageGuide

    var body: some View {
        let (symbol, text) = Self.label(guide.hint)
        VStack(spacing: 6) {
            ZStack {
                Canvas { ctx, size in
                    let n = CoverageGuide.sectorCount, r = min(size.width, size.height) / 2 - 5
                    let center = CGPoint(x: size.width / 2, y: size.height / 2)
                    for (i, seen) in guide.sectors.enumerated() {
                        // Sektor relativ zur Blickrichtung; links drehen (gegen den Uhrzeigersinn) = auf dem Schirm nach links
                        let delta = Double(i) * 2 * .pi / Double(n) - Double(guide.yaw)
                        let mid = -Double.pi / 2 - delta
                        var arc = Path()
                        arc.addArc(center: center, radius: r, startAngle: .radians(mid - 0.22), endAngle: .radians(mid + 0.22), clockwise: false)
                        ctx.stroke(arc, with: .color(seen ? .green : .white.opacity(0.35)), lineWidth: 7)
                    }
                }
                Image(systemName: symbol).font(.title).foregroundStyle(.white)
            }
            .frame(width: 90, height: 90)
            Text(text).font(.caption.bold()).foregroundStyle(.white).multilineTextAlignment(.center)
        }
        .padding(10)
        .background(.black.opacity(0.5), in: .rect(cornerRadius: 12))
        .frame(maxWidth: 170)
        .accessibilityElement(children: .combine)
    }

    static func label(_ hint: CoverageGuide.Hint) -> (String, String) {
        switch hint {
        case .turnLeft: ("arrow.turn.up.left", "Nach links drehen")
        case .turnRight: ("arrow.turn.up.right", "Nach rechts drehen")
        case .keepPanning: ("arrow.left.and.right", "Langsam weiterschwenken")
        case .floor: ("arrow.down", "Kamera kurz zum Boden")
        case .ceiling: ("arrow.up", "Kamera kurz zur Decke")
        case .done: ("checkmark.circle.fill", "Alles erfasst – tippe auf Fertig")
        }
    }
}

/// Abstand und Drehwinkel zwischen zwei Kameraposen.
func apart(_ a: simd_float4x4, _ b: simd_float4x4) -> (meters: Float, radians: Float) {
    let angle = simd_quatf(a.inverse * b).angle  // 0…2π, 350° ist 10° in die andere Richtung
    return (simd_distance(a.columns.3, b.columns.3), min(angle, 2 * .pi - angle))
}

private struct CaptureViewRepresentable: UIViewRepresentable {
    let view: RoomCaptureView
    func makeUIView(context: Context) -> RoomCaptureView { view }
    func updateUIView(_ uiView: RoomCaptureView, context: Context) {}
}
