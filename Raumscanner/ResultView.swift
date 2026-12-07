import QuickLook
import SceneKit
import SwiftUI

struct ResultView: View {
    let scan: Scan
    let store: ScanStore
    @State private var name: String
    @State private var preview: URL?
    @State private var sceneURL: URL?  // SceneKit-Ansicht für Echt- oder Farbmodell

    init(scan: Scan, store: ScanStore) {
        self.scan = scan
        self.store = store
        _name = State(initialValue: scan.name)
    }

    var body: some View {
        List {
            Section("Name") { TextField("Name", text: $name) }
            Section("Grundriss") {
                FloorPlanView(plan: scan.plan).frame(height: 380)
                LabeledContent("Bodenfläche", value: "\(meters(scan.plan.area)) m²")
                LabeledContent("Wände", value: "\(scan.plan.walls.count)")
                LabeledContent("Türen / Fenster", value: "\(scan.plan.doors.count) / \(scan.plan.windows.count)")
            }
            Section {
                Button("Echtes 3D-Modell ansehen", systemImage: "cube.fill") { sceneURL = store.meshModelURL(scan) }
                    .disabled(!FileManager.default.fileExists(atPath: store.meshModelURL(scan).path))
                Button("Punktwolke ansehen", systemImage: "camera.metering.matrix") { sceneURL = store.colorModelURL(scan) }
                    .disabled(!FileManager.default.fileExists(atPath: store.colorModelURL(scan).path))
                Button("Vereinfachtes Modell (RoomPlan)", systemImage: "cube") { preview = store.modelURL(scan) }
                    .disabled(!FileManager.default.fileExists(atPath: store.modelURL(scan).path))
                ShareLink(items: store.exportFiles(scan)) {
                    Label("Exportieren (USDZ, PLY, JSON, PDF)", systemImage: "square.and.arrow.up")
                }
            }
        }
        .navigationTitle(name)
        .navigationBarTitleDisplayMode(.inline)
        .onChange(of: name) { store.rename(scan.id, to: name) }
        .quickLookPreview($preview)
        .sheet(isPresented: Binding(get: { sceneURL != nil }, set: { if !$0 { sceneURL = nil } })) {
            NavigationStack {
                SceneView(scene: sceneURL.flatMap { try? SCNScene(url: $0) }, options: [.allowsCameraControl])
                    .ignoresSafeArea()
                    .navigationTitle("3D-Ansicht")
                    .navigationBarTitleDisplayMode(.inline)
                    .toolbar { Button("Fertig") { sceneURL = nil } }
            }
        }
    }
}
