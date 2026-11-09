import SwiftUI

/// Side view of Flamy: wheel, body, phone on top. The face side carries two small eyes, the
/// camera side a lens dot. A solid arrow shows the face-forward drive direction; a dashed
/// arrow shows camera-first travel.
struct MountDiagram: View {
    var mount: MountOrientation
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    var body: some View {
        Canvas { ctx, size in
            let ink = GraphicsContext.Shading.color(Theme.Palette.text2)
            let midX = size.width / 2
            let wheelR: CGFloat = 16
            let ground = size.height - 6
            // Ground line.
            var floor = Path()
            floor.move(to: CGPoint(x: midX - 90, y: ground)); floor.addLine(to: CGPoint(x: midX + 90, y: ground))
            ctx.stroke(floor, with: .color(Theme.Palette.line), lineWidth: 1)
            // Wheel and body.
            let axle = CGPoint(x: midX, y: ground - wheelR)
            ctx.stroke(Path(ellipseIn: CGRect(x: axle.x - wheelR, y: axle.y - wheelR, width: 2 * wheelR, height: 2 * wheelR)),
                       with: ink, lineWidth: 1.5)
            let body = CGRect(x: midX - 9, y: axle.y - 46, width: 18, height: 46)
            ctx.stroke(Path(roundedRect: body, cornerRadius: 4, style: .continuous), with: ink, lineWidth: 1.5)
            // Phone (edge-on): screen on the right when the face leads (travel = right).
            let phone = CGRect(x: midX - 3, y: body.minY - 40, width: 6, height: 40)
            ctx.fill(Path(roundedRect: phone, cornerRadius: 2, style: .continuous), with: .color(Theme.Palette.text))
            let faceRight = mount == .screenForward
            let faceX = faceRight ? phone.maxX + 4 : phone.minX - 4
            let lensX = faceRight ? phone.minX - 4 : phone.maxX + 4
            for dy in [12.0, 22.0] {   // eyes on the screen side
                let eye = CGRect(x: faceX - 1.5, y: phone.minY + dy, width: 3, height: 5)
                ctx.fill(Path(roundedRect: eye, cornerRadius: 1.5), with: .color(Theme.Palette.ember))
            }
            ctx.fill(Path(ellipseIn: CGRect(x: lensX - 3, y: phone.minY + 5, width: 6, height: 6)), with: ink)
            // Arrows: travel (solid) to the right, camera-first (dashed) toward the lens side.
            let y = axle.y - 4
            arrow(&ctx, from: CGPoint(x: midX + 30, y: y), to: CGPoint(x: midX + 74, y: y), dashed: false)
            if faceRight {
                arrow(&ctx, from: CGPoint(x: midX - 30, y: y), to: CGPoint(x: midX - 74, y: y), dashed: true)
            }
        }
        .animation(Theme.Motion.adaptive(reduceMotion), value: mount)
        .accessibilityElement()
        .accessibilityLabel(mount == .screenForward
            ? "Diagram: face toward the direction of travel, camera looking back. Flamy reverses camera first to see."
            : "Diagram: camera toward the direction of travel, face looking back.")
    }

    private func arrow(_ ctx: inout GraphicsContext, from a: CGPoint, to b: CGPoint, dashed: Bool) {
        var p = Path()
        p.move(to: a); p.addLine(to: b)
        let dir: CGFloat = b.x > a.x ? 1 : -1
        p.move(to: CGPoint(x: b.x - 7 * dir, y: b.y - 5)); p.addLine(to: b); p.addLine(to: CGPoint(x: b.x - 7 * dir, y: b.y + 5))
        let style = StrokeStyle(lineWidth: 1.5, lineCap: .round, lineJoin: .round, dash: dashed ? [3, 4] : [])
        ctx.stroke(p, with: .color(dashed ? Theme.Palette.text2 : Theme.Palette.text), style: style)
    }
}
