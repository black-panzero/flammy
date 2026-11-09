import SwiftUI

/// Design tokens from docs/DESIGN.md. Colours live in Colors.xcassets (light + dark variants);
/// this file names them and holds type, radii and motion so views never hard-code values.
enum Theme {
    enum Palette {
        static let bg = Color("bg")
        static let surface = Color("surface")
        static let surface2 = Color("surface2")
        static let line = Color("line")
        static let text = Color("text")
        static let text2 = Color("text2")
        static let ember = Color("ember")
        static let emberSoft = Color("emberSoft")
        static let ok = Color("ok")
        static let warn = Color("warn")
        static let danger = Color("danger")
        /// Flamy's eyes: warm white, only ever on true black.
        static let eye = Color("eye")
        static let faceBlack = Color.black
    }

    /// 4-pt grid.
    enum Space {
        static let xs: CGFloat = 4
        static let s: CGFloat = 8
        static let m: CGFloat = 12
        static let l: CGFloat = 16
        static let xl: CGFloat = 24
        static let xxl: CGFloat = 32
    }

    enum Radius {
        static let control: CGFloat = 10
        static let card: CGFloat = 16
        static let sheet: CGFloat = 24
    }

    /// Scale 12 · 13 · 15 · 17 · 22 · 28 · 34 · 48 maps onto Dynamic Type styles (weights 400/500/600).
    enum Font {
        static let telemetry = SwiftUI.Font.system(.caption, design: .monospaced).weight(.regular)
        static let flamy = SwiftUI.Font.system(.body, design: .rounded).weight(.medium)
        static let flamyLarge = SwiftUI.Font.system(.title2, design: .rounded).weight(.medium)
        static let numeral = SwiftUI.Font.system(.title, design: .rounded).weight(.semibold)
        static let label = SwiftUI.Font.subheadline.weight(.medium)
        static let section = SwiftUI.Font.footnote.weight(.semibold)
    }

    enum Motion {
        /// Default interactive spring (response 0.4, damping 0.86).
        static let spring = Animation.spring(response: 0.4, dampingFraction: 0.86)
        /// Snappier, for controls under the finger.
        static let snappy = Animation.spring(response: 0.35, dampingFraction: 0.8)
        /// Sheets and large surfaces.
        static let gentle = Animation.spring(response: 0.5, dampingFraction: 0.9)

        /// Reduce Motion: cross-fade instead of travel.
        static func adaptive(_ reduceMotion: Bool, _ animation: Animation = spring) -> Animation {
            reduceMotion ? .easeInOut(duration: 0.2) : animation
        }
    }
}

extension View {
    /// Card surface: continuous corners, one soft elevation in light mode, surface steps in dark.
    func cardSurface(radius: CGFloat = Theme.Radius.card) -> some View {
        modifier(CardSurface(radius: radius))
    }
}

private struct CardSurface: ViewModifier {
    let radius: CGFloat
    @Environment(\.colorScheme) private var scheme

    func body(content: Content) -> some View {
        content
            .background(Theme.Palette.surface, in: RoundedRectangle(cornerRadius: radius, style: .continuous))
            .overlay(RoundedRectangle(cornerRadius: radius, style: .continuous).strokeBorder(Theme.Palette.line, lineWidth: 1))
            .shadow(color: .black.opacity(scheme == .dark ? 0 : 0.04), radius: 1, y: 1)
            .shadow(color: .black.opacity(scheme == .dark ? 0 : 0.06), radius: 12, y: 8)
    }
}
