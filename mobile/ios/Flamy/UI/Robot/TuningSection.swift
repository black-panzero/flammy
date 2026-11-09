import SwiftUI

/// Advanced tuning: every firmware parameter, behind a disclosure. Values apply live
/// (PARAM_SET on release; the robot answers with the clamped value) and persist with Save.
struct TuningSection: View {
    @Environment(AppModel.self) private var model
    @State private var expanded = false
    @State private var confirmDefaults = false

    var body: some View {
        Section {
            DisclosureGroup("Advanced tuning", isExpanded: $expanded) {
                if model.link.params.isEmpty {
                    HStack {
                        Text("Waiting for parameters…").foregroundStyle(Theme.Palette.text2)
                        Spacer()
                        Button("Ask again") { model.link.requestParams() }
                    }
                }
                ForEach(ParamSpec.Group.allCases, id: \.self) { group in
                    let specs = ParamSpec.all.filter { $0.group == group }
                    Text(group.rawValue)
                        .font(Theme.Font.section)
                        .foregroundStyle(Theme.Palette.text2)
                        .padding(.top, Theme.Space.s)
                    ForEach(specs) { spec in
                        ParamRow(spec: spec)
                    }
                }
                HStack {
                    Button("Save to robot") {
                        model.link.saveParams()
                        Haptics.success()
                    }
                    .buttonStyle(.borderedProminent)
                    Spacer()
                    Button("Defaults…") { confirmDefaults = true }
                        .confirmationDialog("Send the default value for every parameter? Saved values stay until you save again.",
                                            isPresented: $confirmDefaults, titleVisibility: .visible) {
                            Button("Send defaults") {
                                for spec in ParamSpec.all { model.link.setParam(spec.id, spec.defaultValue) }
                            }
                        }
                }
                .padding(.vertical, Theme.Space.s)
            }
        } footer: {
            Text("Changes apply immediately. Tune with Flamy held or on a stand.")
        }
        .onChange(of: expanded) { _, open in if open, model.link.params.isEmpty { model.link.requestParams() } }
    }
}

private struct ParamRow: View {
    @Environment(AppModel.self) private var model
    var spec: ParamSpec
    @State private var draft: Float?

    var body: some View {
        let robotValue = model.link.params[spec.id] ?? spec.defaultValue
        let value = draft ?? robotValue
        if spec.isFlag {
            Toggle(spec.label, isOn: Binding(get: { value >= 0.5 }, set: { model.link.setParam(spec.id, $0 ? 1 : 0) }))
        } else {
            VStack(alignment: .leading, spacing: Theme.Space.xs) {
                HStack {
                    Text(spec.label).font(.subheadline)
                    Spacer()
                    Text(Self.format(value, spec))
                        .font(Theme.Font.telemetry)
                        .monospacedDigit()
                        .foregroundStyle(draft == nil ? Theme.Palette.text2 : Theme.Palette.ember)
                }
                Slider(value: Binding(get: { Double(value) }, set: { draft = spec.isInteger ? Float($0.rounded()) : Float($0) }),
                       in: Double(spec.min)...Double(spec.max)) { editing in
                    if !editing, let draft {
                        model.link.setParam(spec.id, draft)
                        self.draft = nil
                    }
                }
                .accessibilityLabel(spec.label)
                .accessibilityValue(Self.format(value, spec))
            }
        }
    }

    static func format(_ v: Float, _ spec: ParamSpec) -> String {
        let number = spec.isInteger ? String(format: "%.0f", v) : (abs(v) < 0.1 ? String(format: "%.4f", v) : String(format: "%.3f", v))
        return spec.unit.isEmpty ? number : "\(number) \(spec.unit)"
    }
}
