import SwiftUI
import simd

func meters(_ v: Float) -> String { v.formatted(.number.precision(.fractionLength(2))) }

/// Draufsicht: Boden grau, Wände mit Länge, Türen orange, Fenster blau.
struct FloorPlanView: View {
    let plan: FloorPlan

    var body: some View {
        VStack(spacing: 8) {
            Canvas { ctx, size in
                let pts = plan.walls.flatMap { [$0.start, $0.end] } + plan.floors.flatMap { $0 }
                guard var lo = pts.first else { return }
                var hi = lo
                for p in pts { lo = simd_min(lo, p); hi = simd_max(hi, p) }

                let pad: CGFloat = 36
                let span = simd_max(hi - lo, [0.01, 0.01])
                let scale = min((size.width - 2 * pad) / CGFloat(span.x), (size.height - 2 * pad) / CGFloat(span.y))
                func pt(_ p: SIMD2<Float>) -> CGPoint {
                    CGPoint(x: pad + CGFloat(p.x - lo.x) * scale, y: pad + CGFloat(p.y - lo.y) * scale)
                }
                func line(_ s: Segment) -> Path { Path { $0.move(to: pt(s.start)); $0.addLine(to: pt(s.end)) } }

                for f in plan.floors where f.count > 2 {
                    ctx.fill(Path { $0.addLines(f.map(pt)); $0.closeSubpath() }, with: .color(.gray.opacity(0.2)))
                }
                for w in plan.walls { ctx.stroke(line(w), with: .foreground, lineWidth: 3) }
                for d in plan.doors { ctx.stroke(line(d), with: .color(.orange), lineWidth: 6) }
                for w in plan.windows { ctx.stroke(line(w), with: .color(.blue), lineWidth: 6) }

                // Länge neben die Wand schreiben, um 14 pt senkrecht versetzt.
                for w in plan.walls where w.length > 0.3 {
                    let a = pt(w.start), b = pt(w.end)
                    let len = max(hypot(b.x - a.x, b.y - a.y), 1)
                    let mid = CGPoint(x: (a.x + b.x) / 2 - (b.y - a.y) / len * 14,
                                      y: (a.y + b.y) / 2 + (b.x - a.x) / len * 14)
                    ctx.draw(Text("\(meters(w.length)) m").font(.caption2), at: mid)
                }
            }
            HStack(spacing: 16) {
                Label("Wand", systemImage: "minus").foregroundStyle(.primary)
                Label("Tür", systemImage: "minus").foregroundStyle(.orange)
                Label("Fenster", systemImage: "minus").foregroundStyle(.blue)
            }
            .font(.caption)
        }
    }
}

#Preview {
    FloorPlanView(plan: FloorPlan(
        walls: [.init(start: [0, 0], end: [4, 0]), .init(start: [4, 0], end: [4, 3]),
                .init(start: [4, 3], end: [0, 3]), .init(start: [0, 3], end: [0, 0])],
        doors: [.init(start: [0.5, 3], end: [1.4, 3])],
        windows: [.init(start: [4, 1], end: [4, 2])],
        floors: [[[0, 0], [4, 0], [4, 3], [0, 3]]]))
    .padding()
}
