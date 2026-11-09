import SwiftUI
import UIKit

/// "Checking the front door… → Open, 92% · photo"
struct MissionCard: View {
    var mission: Mission
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    var body: some View {
        VStack(alignment: .leading, spacing: Theme.Space.m) {
            HStack(alignment: .firstTextBaseline) {
                Text(mission.title)
                    .font(.headline)
                    .foregroundStyle(Theme.Palette.text)
                Spacer()
                StatusTag(status: mission.status)
            }

            VStack(alignment: .leading, spacing: Theme.Space.s) {
                ForEach(mission.steps) { step in
                    StepRow(step: step)
                }
            }

            if let report = mission.report {
                ReportView(report: report)
                    .transition(reduceMotion ? .opacity : .opacity.combined(with: .scale(scale: 0.98, anchor: .top)))
            }
        }
        .padding(Theme.Space.l)
        .cardSurface()
        .animation(Theme.Motion.adaptive(reduceMotion), value: mission)
        .accessibilityElement(children: .combine)
    }
}

private struct StatusTag: View {
    var status: Mission.Status

    var body: some View {
        let (text, color): (String, Color) = switch status {
        case .queued: ("Queued", Theme.Palette.text2)
        case .running: ("Running", Theme.Palette.ember)
        case .done: ("Done", Theme.Palette.ok)
        case .failed: ("Didn't finish", Theme.Palette.danger)
        case .aborted: ("Stopped", Theme.Palette.text2)
        }
        Text(text)
            .font(.footnote.weight(.medium))
            .foregroundStyle(color)
    }
}

private struct StepRow: View {
    var step: MissionStep

    var body: some View {
        HStack(spacing: Theme.Space.s) {
            Group {
                switch step.status {
                case .pending: Image(systemName: "circle").foregroundStyle(Theme.Palette.line)
                case .running: ProgressView().controlSize(.mini)
                case .done: Image(systemName: "checkmark.circle.fill").foregroundStyle(Theme.Palette.ok)
                case .failed: Image(systemName: "xmark.circle.fill").foregroundStyle(Theme.Palette.danger)
                case .skipped: Image(systemName: "minus.circle").foregroundStyle(Theme.Palette.text2)
                }
            }
            .font(.subheadline)
            .frame(width: 20)
            Text(step.label)
                .font(.subheadline)
                .foregroundStyle(step.status == .pending || step.status == .skipped ? Theme.Palette.text2 : Theme.Palette.text)
        }
    }
}

private struct ReportView: View {
    var report: MissionReport
    @State private var expanded = false

    var body: some View {
        VStack(alignment: .leading, spacing: Theme.Space.s) {
            if let photo = report.photo, let image = UIImage(data: photo) {
                Image(uiImage: image)
                    .resizable()
                    .scaledToFill()
                    .frame(maxWidth: .infinity)
                    .frame(height: expanded ? 320 : 180)
                    .clipShape(RoundedRectangle(cornerRadius: Theme.Radius.control, style: .continuous))
                    .onTapGesture { withAnimation(Theme.Motion.spring) { expanded.toggle() } }
                    .accessibilityLabel("Photo Flamy took")
                    .accessibilityAddTraits(.isImage)
            }
            if let verdict = report.verdict {
                HStack(alignment: .firstTextBaseline, spacing: Theme.Space.s) {
                    Text(verdict.capitalizedFirst)
                        .font(Theme.Font.numeral)
                        .foregroundStyle(Theme.Palette.text)
                    if let c = report.confidence {
                        Text("\(Int((c * 100).rounded()))%")
                            .font(.title3.weight(.medium))
                            .monospacedDigit()
                            .foregroundStyle(Theme.Palette.text2)
                    }
                }
            }
            if !report.text.isEmpty {
                Text(report.text)
                    .font(.subheadline)
                    .foregroundStyle(Theme.Palette.text2)
            }
        }
    }
}
