import SwiftUI

struct RobotView: View {
    @Environment(AppModel.self) private var model
    @State private var pairing = false
    @State private var confirmCalibrate = false

    var body: some View {
        @Bindable var settings = model.settings
        Form {
            Section("Connection") {
                Picker("Robot", selection: Binding(get: { settings.transport }, set: { model.setTransport($0) })) {
                    ForEach(TransportKind.allCases) { Text($0.title).tag($0) }
                }
                .pickerStyle(.segmented)
                .listRowSeparator(.hidden)

                LabeledContent("Status") {
                    Text(model.link.status.label)
                        .foregroundStyle(model.link.isConnected ? Theme.Palette.ok : Theme.Palette.text2)
                }
                if let rssi = model.link.rssi {
                    LabeledContent("Signal") { Text("\(rssi) dBm").font(Theme.Font.telemetry).monospacedDigit() }
                }
                if settings.transport == .bluetooth {
                    Button("Pair a Flamy…") { pairing = true }
                }
                if settings.transport == .studioSim {
                    TextField("Laptop IP, e.g. 192.168.1.20", text: $settings.studioHost)
                        .keyboardType(.numbersAndPunctuation)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                        .onSubmit { model.connectRobot() }
                    Text("Talks FWP1 over UDP to the Studio sim robot on port 4211. The sim must listen on the laptop's LAN address, not 127.0.0.1.")
                        .font(.footnote)
                        .foregroundStyle(Theme.Palette.text2)
                }
            }

            if model.link.isConnected {
                Section("Robot") {
                    if let f = model.robot.batteryFraction {
                        LabeledContent("Battery") {
                            Text("\(Int(f * 100))%  ·  \(String(format: "%.2f V", model.robot.batteryVolts))")
                                .font(Theme.Font.telemetry).monospacedDigit()
                        }
                    }
                    if let info = model.link.info {
                        LabeledContent("Name", value: info.name)
                        LabeledContent("Firmware", value: info.firmware)
                        LabeledContent("Board", value: "\(info.boardName) · \(info.motorName)")
                    }
                    LabeledContent("Telemetry") {
                        Text(String(format: "%.0f Hz", model.robot.rxHz)).font(Theme.Font.telemetry).monospacedDigit()
                    }
                    Button("Calibrate IMU…") { confirmCalibrate = true }
                        .confirmationDialog("Lay Flamy flat and keep it still for a few seconds.",
                                            isPresented: $confirmCalibrate, titleVisibility: .visible) {
                            Button("Calibrate") { model.link.setMode(.calibrateIMU) }
                        }
                }
                WiFiSection()
            }

            Section {
                Toggle("Camera & vision", isOn: Binding(get: { settings.perceptionEnabled }, set: { model.setPerception($0) }))
                VStack(alignment: .leading, spacing: Theme.Space.m) {
                    Picker("Phone mount", selection: Binding(get: { settings.mountOrientation }, set: { model.setMount($0) })) {
                        ForEach(MountOrientation.allCases) { Text($0.title).tag($0) }
                    }
                    .pickerStyle(.segmented)
                    MountDiagram(mount: settings.mountOrientation)
                        .frame(height: 96)
                        .frame(maxWidth: .infinity)
                    Text(settings.mountOrientation.explanation)
                        .font(.footnote)
                        .foregroundStyle(Theme.Palette.text2)
                }
                .padding(.vertical, Theme.Space.xs)
                Toggle("Listen for \u{201C}Hey Flamy\u{201D}", isOn: Binding(get: { settings.wakePhraseEnabled }, set: { model.setWakePhrase($0) }))
            } header: {
                Text("Senses")
            } footer: {
                Text(model.perception.isSupported ? "Speech is recognised on this iPhone when possible." : "This device can't run ARKit world tracking.")
            }

            ClaudeSection()
            StudioSection()
            TuningSection()

            if !model.link.logs.isEmpty {
                Section {
                    DisclosureGroup("Robot log") {
                        ForEach(Array(model.link.logs.suffix(30).enumerated()), id: \.offset) { _, line in
                            Text(line).font(Theme.Font.telemetry).foregroundStyle(Theme.Palette.text2)
                        }
                    }
                }
            }
        }
        .scrollContentBackground(.hidden)
        .fullScreenCover(isPresented: $pairing) { PairingView() }
    }
}

private struct WiFiSection: View {
    @Environment(AppModel.self) private var model
    @State private var ssid = ""
    @State private var password = ""
    @State private var sent = false

    var body: some View {
        Section {
            TextField("Network name", text: $ssid)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
            SecureField("Password", text: $password)
            Button(sent ? "Sent. Flamy will join in a moment" : "Send to Flamy") {
                model.link.sendWiFi(ssid: ssid, password: password)
                sent = true
                password = ""
                Haptics.success()
            }
            .disabled(ssid.isEmpty || model.link.transportKind == .studioSim)
        } header: {
            Text("Wi-Fi")
        } footer: {
            Text("Lets Studio reach Flamy directly. Sent over Bluetooth; the password is not stored on this phone.")
        }
    }
}

private struct ClaudeSection: View {
    @Environment(AppModel.self) private var model
    @State private var key = ""
    @State private var hasKey = false

    var body: some View {
        @Bindable var settings = model.settings
        Section {
            if hasKey {
                LabeledContent("API key") { Text("Saved in Keychain").foregroundStyle(Theme.Palette.text2) }
                Button("Remove key", role: .destructive) {
                    Keychain.write(nil, for: Keychain.anthropicAccount)
                    hasKey = false
                }
            } else {
                SecureField("Claude API key", text: $key)
                    .textInputAutocapitalization(.never)
                    .autocorrectionDisabled()
                    .onSubmit(save)
                Button("Save key", action: save).disabled(key.isEmpty)
            }
            TextField("Model", text: $settings.claudeModel)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
                .font(Theme.Font.telemetry)
            Toggle("Fallback on refusal", isOn: $settings.claudeFallbacks)
        } header: {
            Text("Claude")
        } footer: {
            Text("Used to understand open-ended requests and to judge photos (\u{201C}is the door open?\u{201D}). Simple commands always work offline.")
        }
        .onAppear { hasKey = !(Keychain.read(Keychain.anthropicAccount) ?? "").isEmpty }
    }

    private func save() {
        let trimmed = key.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return }
        hasKey = Keychain.write(trimmed, for: Keychain.anthropicAccount)
        key = ""
        if hasKey { Haptics.success() } else { Haptics.error() }
    }
}

private struct StudioSection: View {
    @Environment(AppModel.self) private var model

    var body: some View {
        @Bindable var settings = model.settings
        Section {
            TextField("Laptop IP", text: $settings.studioHost)
                .keyboardType(.numbersAndPunctuation)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
            Toggle("Connect to Studio", isOn: Binding(get: { settings.studioEnabled }, set: { model.setStudio($0) }))
            if settings.studioEnabled {
                LabeledContent("Status") {
                    Text(model.studio.status.label)
                        .foregroundStyle(model.studio.isConnected ? Theme.Palette.ok : Theme.Palette.text2)
                }
            }
        } header: {
            Text("Studio")
        } footer: {
            Text("Optional. Streams the camera, pose and missions to Perceptx Studio at ws://\(settings.studioHost.isEmpty ? "laptop" : settings.studioHost):8765/phone. Flamy keeps working without it.")
        }
    }
}
