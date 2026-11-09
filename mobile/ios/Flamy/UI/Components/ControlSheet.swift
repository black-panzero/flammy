import SwiftUI

enum ControlSection: String, CaseIterable, Identifiable {
    case drive, talk, places, robot
    var id: String { rawValue }
    var title: String { rawValue.capitalized }
    var symbol: String {
        switch self {
        case .drive: "dot.circle.and.hand.point.up.left.fill"
        case .talk: "bubble.left.and.bubble.right"
        case .places: "mappin.and.ellipse"
        case .robot: "gearshape"
        }
    }
}

/// The sheet that rises over the face: Drive · Talk · Places · Robot.
struct ControlSheet: View {
    @Binding var section: ControlSection
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    var body: some View {
        VStack(spacing: 0) {
            Picker("Section", selection: $section) {
                ForEach(ControlSection.allCases) { s in
                    Text(s.title).tag(s)
                }
            }
            .pickerStyle(.segmented)
            .padding(.horizontal, Theme.Space.l)
            .padding(.top, Theme.Space.xl)
            .padding(.bottom, Theme.Space.m)

            Group {
                switch section {
                case .drive: DriveView()
                case .talk: TalkView()
                case .places: PlacesView()
                case .robot: RobotView()
                }
            }
            .frame(maxWidth: .infinity, maxHeight: .infinity, alignment: .top)
            .transition(.opacity)
        }
        .background(Theme.Palette.bg)
        .animation(Theme.Motion.adaptive(reduceMotion, .easeInOut(duration: 0.18)), value: section)
        .tint(Theme.Palette.ember)
    }
}
