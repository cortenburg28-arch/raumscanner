import Foundation
import RoomPlan
import SceneKit
import SwiftUI

struct Scan: Codable, Identifiable {
    var id = UUID()
    var name: String
    var date = Date()
    var plan: FloorPlan
}

/// Jeder Scan liegt in Documents/<id>/: scan.json (Name + Grundriss), rooms.json (RoomPlan-Rohdaten), model.usdz, grundriss.pdf.
@MainActor @Observable
final class ScanStore {
    private(set) var scans: [Scan] = []
    private let root = URL.documentsDirectory

    init() { load() }

    func folder(_ s: Scan) -> URL { root.appending(path: s.id.uuidString, directoryHint: .isDirectory) }
    func modelURL(_ s: Scan) -> URL { folder(s).appending(path: "model.usdz") }

    /// Nur Dateien, die es wirklich gibt (Export kann einzeln fehlschlagen).
    func exportFiles(_ s: Scan) -> [URL] {
        ["model.usdz", "echtmodell.ply", "farbmodell.ply", "rooms.json", "grundriss.pdf"].map { folder(s).appending(path: $0) }
            .filter { FileManager.default.fileExists(atPath: $0.path) }
    }

    func load() {
        let dirs = (try? FileManager.default.contentsOfDirectory(at: root, includingPropertiesForKeys: nil)) ?? []
        scans = dirs.compactMap { try? JSONDecoder().decode(Scan.self, from: Data(contentsOf: $0.appending(path: "scan.json"))) }
            .sorted { $0.date > $1.date }
    }

    /// Farbige Punktwolke als SceneKit-Datei, zum Ansehen in der App.
    func colorModelURL(_ s: Scan) -> URL { folder(s).appending(path: "farbmodell.scn") }
    /// Eingefärbtes LiDAR-Netz – sieht aus wie der echte Raum.
    func meshModelURL(_ s: Scan) -> URL { folder(s).appending(path: "echtmodell.scn") }

    func save(rooms: [CapturedRoom], cloud: PointCloud, mesh: ColorMesh, keyframes: [Keyframe]) async throws -> Scan {
        let structure = rooms.count > 1
            ? try await StructureBuilder(options: [.beautifyObjects]).capturedStructure(from: rooms)
            : nil
        let plan = structure.map { FloorPlan(structure: $0) } ?? FloorPlan(room: rooms[0])
        let scan = Scan(name: "Scan \(Date().formatted(date: .abbreviated, time: .shortened))", plan: plan)
        let dir = folder(scan)

        // Erst die Rohdaten sichern – die Exporte lassen sich daraus später neu erzeugen.
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        try JSONEncoder().encode(rooms).write(to: dir.appending(path: "rooms.json"))
        try write(scan)
        scans.insert(scan, at: 0)

        if let structure { try? structure.export(to: modelURL(scan)) } else { try? rooms[0].export(to: modelURL(scan)) }
        renderPDF(plan, to: dir.appending(path: "grundriss.pdf"))
        if !cloud.points.isEmpty {
            // Hunderttausende Punkte/Dreiecke: im Hintergrund schreiben, damit die Oberfläche nicht einfriert.
            let ply = dir.appending(path: "farbmodell.ply"), scn = colorModelURL(scan)
            let meshPly = dir.appending(path: "echtmodell.ply"), meshScn = meshModelURL(scan)
            // Wände und Boden aus RoomPlan (gleiches Weltsystem wie die AR-Sitzung): wellige Flächen werden eben.
            let planes = rooms.flatMap { $0.walls.map { SnapPlane(wall: $0.transform, size: $0.dimensions) } }
                + rooms.flatMap { $0.floors.map { SnapPlane(floorAt: $0.transform.columns.3.y) } }
            await Task.detached(priority: .userInitiated) {
                let flat = cloud.snapped(to: planes)
                try? flat.ply().write(to: ply)
                writeScene(flat.geometry(pointSize: CGFloat(cloud.voxel) * 1.5, maxRadius: 60), to: scn)  // Punkte wachsen beim Zoomen mit → keine Lücken
                guard !mesh.faces.isEmpty else { return }
                var colored = mesh.welded().refined().withoutFragments()
                colored.paint(from: cloud, keyframes: keyframes)
                colored.snap(to: planes)
                try? colored.ply().write(to: meshPly)
                writeScene(colored.geometry(), to: meshScn)
            }.value
        }
        return scan
    }

    func rename(_ id: UUID, to name: String) {
        guard let i = scans.firstIndex(where: { $0.id == id }) else { return }
        scans[i].name = name
        try? write(scans[i])
    }

    func delete(at offsets: IndexSet) {
        for i in offsets { try? FileManager.default.removeItem(at: folder(scans[i])) }
        scans.remove(atOffsets: offsets)
    }

    private func write(_ s: Scan) throws {
        try JSONEncoder().encode(s).write(to: folder(s).appending(path: "scan.json"), options: .atomic)
    }

    private func renderPDF(_ plan: FloorPlan, to url: URL) {
        let renderer = ImageRenderer(content: FloorPlanView(plan: plan)
            .frame(width: 800, height: 800).background(.white).environment(\.colorScheme, .light))
        renderer.render { size, draw in
            var box = CGRect(origin: .zero, size: size)
            guard let ctx = CGContext(url as CFURL, mediaBox: &box, nil) else { return }
            ctx.beginPDFPage(nil)
            draw(ctx)
            ctx.endPDFPage()
            ctx.closePDF()
        }
    }
}

private func writeScene(_ geometry: SCNGeometry, to url: URL) {
    let scene = SCNScene()
    scene.rootNode.addChildNode(SCNNode(geometry: geometry))
    scene.write(to: url, options: nil, delegate: nil, progressHandler: nil)
}
