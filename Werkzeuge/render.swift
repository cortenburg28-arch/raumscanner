// Rendert ein Modell (.scn/.usdz) als PNG von einem festen Standpunkt aus, für Vorher/Nachher-Vergleiche.
// Übersetzen: swiftc -O Werkzeuge/render.swift -o /tmp/render
// Aufruf: render <modell> <ausgabe.png> <kamera x y z> <ziel x y z> [ausrichtung.json]
// Koordinaten in der ARKit-Welt des Scans; ausrichtung.json (von posenvergleich.py) setzt ein Photogrammetrie-Modell dorthin.
import AppKit
import SceneKit

let a = CommandLine.arguments
guard a.count >= 9 else { print("Aufruf: render <modell> <png> cx cy cz tx ty tz [ausrichtung.json]"); exit(1) }
let v = a[3...8].map { CGFloat(Double($0)!) }
let scene = try SCNScene(url: URL(fileURLWithPath: a[1]))
let model = SCNNode()
scene.rootNode.childNodes.forEach { model.addChildNode($0) }
scene.rootNode.addChildNode(model)
if a.count > 9 {
    let m = try JSONDecoder().decode([Float].self, from: Data(contentsOf: URL(fileURLWithPath: a[9])))
    model.simdTransform = simd_float4x4(SIMD4(m[0...3]), SIMD4(m[4...7]), SIMD4(m[8...11]), SIMD4(m[12...15]))
}
let cam = SCNNode()
cam.camera = SCNCamera()
cam.camera!.fieldOfView = 75
cam.camera!.zNear = 0.05
cam.position = SCNVector3(v[0], v[1], v[2])
cam.look(at: SCNVector3(v[3], v[4], v[5]))
scene.rootNode.addChildNode(cam)
scene.background.contents = NSColor.black

let r = SCNRenderer(device: MTLCreateSystemDefaultDevice(), options: nil)
r.scene = scene
r.pointOfView = cam
r.autoenablesDefaultLighting = true  // Photogrammetrie-Modelle haben Licht-Materialien; Farbmodelle sind ohnehin „constant“
let img = r.snapshot(atTime: 0, with: CGSize(width: 1600, height: 1200), antialiasingMode: .multisampling4X)
let png = NSBitmapImageRep(data: img.tiffRepresentation!)!.representation(using: .png, properties: [:])!
try png.write(to: URL(fileURLWithPath: a[2]))
