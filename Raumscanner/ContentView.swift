import RoomPlan
import SwiftUI

struct ContentView: View {
    @State private var store = ScanStore()
    @State private var scanning = false
    @State private var saving = false
    @State private var errorText: String?
    @State private var path: [UUID] = []

    var body: some View {
        NavigationStack(path: $path) {
            List {
                ForEach(store.scans) { s in
                    NavigationLink(value: s.id) {
                        VStack(alignment: .leading) {
                            Text(s.name).font(.headline)
                            Text("\(s.date.formatted(date: .abbreviated, time: .shortened)) · \(meters(s.plan.area)) m²")
                                .font(.subheadline).foregroundStyle(.secondary)
                        }
                    }
                }
                .onDelete { store.delete(at: $0) }
            }
            .overlay {
                if store.scans.isEmpty { ContentUnavailableView("Noch keine Scans", systemImage: "cube.transparent") }
                if saving { ProgressView("Wird gespeichert …").padding().background(.regularMaterial, in: .rect(cornerRadius: 12)) }
            }
            .safeAreaInset(edge: .bottom) {
                if !RoomCaptureSession.isSupported {
                    Text("Dieses Gerät hat keinen LiDAR-Sensor. Scannen geht nur auf einem iPhone Pro ab 12 Pro – gespeicherte Scans kannst du trotzdem ansehen.")
                        .font(.footnote).padding().frame(maxWidth: .infinity).background(.yellow.opacity(0.3))
                }
            }
            .navigationTitle("Raumscanner")
            .toolbar {
                Button("Neuer Scan", systemImage: "plus") { scanning = true }
                    .disabled(!RoomCaptureSession.isSupported || saving)
            }
            .navigationDestination(for: UUID.self) { id in
                if let scan = store.scans.first(where: { $0.id == id }) { ResultView(scan: scan, store: store) }
            }
            .fullScreenCover(isPresented: $scanning) {
                ScanScreen { rooms, cloud, mesh, keyframes in save(rooms, cloud, mesh, keyframes) }
            }
            .alert("Fehler", isPresented: Binding(get: { errorText != nil }, set: { if !$0 { errorText = nil } })) {
            } message: {
                Text(errorText ?? "")
            }
        }
    }

    private func save(_ rooms: [CapturedRoom], _ cloud: PointCloud, _ mesh: ColorMesh, _ keyframes: [Keyframe]) {
        guard !rooms.isEmpty else { errorText = "Es wurde kein Raum erkannt."; return }
        saving = true
        Task {
            defer { saving = false }
            do {
                let scan = try await store.save(rooms: rooms, cloud: cloud, mesh: mesh, keyframes: keyframes)
                path = [scan.id]
            } catch { errorText = "Speichern fehlgeschlagen: \(error.localizedDescription)" }
        }
    }
}
