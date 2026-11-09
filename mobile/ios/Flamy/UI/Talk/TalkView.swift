import SwiftUI

struct TalkView: View {
    @Environment(AppModel.self) private var model
    @State private var draft = ""
    @FocusState private var typing: Bool

    private var suggestions: [String] {
        var chips = ["Come here", "Follow me", "Look at me"]
        if let door = model.places.places.first(where: { $0.name.lowercased().contains("door") }) {
            chips.insert("Check the \(door.name.lowercased())", at: 0)
        } else {
            chips.insert("Check the front door", at: 0)
        }
        if let place = model.places.places.first { chips.append("Go to \(place.name.lowercased())") }
        chips.append("Dance")
        return chips
    }

    var body: some View {
        VStack(spacing: 0) {
            ScrollViewReader { reader in
                ScrollView {
                    LazyVStack(spacing: Theme.Space.m) {
                        if model.brain.transcript.isEmpty {
                            EmptyTalk()
                        }
                        ForEach(model.brain.transcript) { entry in
                            TranscriptBubble(entry: entry)
                                .id(entry.id)
                            if let id = entry.missionID, let mission = model.missions.missions.first(where: { $0.id == id }),
                               mission.showsCard {
                                MissionCard(mission: mission)
                            }
                        }
                        if model.listener.isListening {
                            ListeningBubble(text: model.listener.partial)
                        }
                        Color.clear.frame(height: 1).id("bottom")
                    }
                    .padding(.horizontal, Theme.Space.l)
                    .padding(.top, Theme.Space.s)
                }
                .scrollDismissesKeyboard(.interactively)
                .onChange(of: model.brain.transcript.count) { _, _ in
                    withAnimation(Theme.Motion.spring) { reader.scrollTo("bottom", anchor: .bottom) }
                }
            }

            SuggestionChips(suggestions: suggestions) { model.brain.hear($0) }
                .padding(.vertical, Theme.Space.s)

            TalkBar(draft: $draft, typing: $typing)
                .padding(.horizontal, Theme.Space.l)
                .padding(.bottom, Theme.Space.m)
        }
    }
}

private struct EmptyTalk: View {
    var body: some View {
        VStack(spacing: Theme.Space.s) {
            Text("Ask Flamy something")
                .font(.headline)
                .foregroundStyle(Theme.Palette.text)
            Text("Hold the mic and speak, or say \u{201C}Hey Flamy\u{201D} when wake listening is on. Saved places can be checked: \u{201C}Is the front door open?\u{201D}")
                .font(.subheadline)
                .foregroundStyle(Theme.Palette.text2)
                .multilineTextAlignment(.center)
        }
        .padding(.vertical, Theme.Space.xxl)
        .frame(maxWidth: .infinity)
    }
}

struct TranscriptBubble: View {
    var entry: TranscriptEntry

    var body: some View {
        let isFlamy = entry.role == .flamy
        HStack {
            if !isFlamy { Spacer(minLength: 48) }
            Text(entry.text)
                .font(isFlamy ? Theme.Font.flamy : .body)
                .foregroundStyle(Theme.Palette.text)
                .padding(.horizontal, 14)
                .padding(.vertical, 10)
                .background(isFlamy ? Theme.Palette.surface : Theme.Palette.surface2,
                            in: RoundedRectangle(cornerRadius: 18, style: .continuous))
                .overlay {
                    if isFlamy {
                        RoundedRectangle(cornerRadius: 18, style: .continuous).strokeBorder(Theme.Palette.line, lineWidth: 1)
                    }
                }
            if isFlamy { Spacer(minLength: 48) }
        }
        .accessibilityElement(children: .combine)
        .accessibilityLabel("\(isFlamy ? "Flamy" : "You"): \(entry.text)")
        .transition(.opacity.combined(with: .move(edge: .bottom)))
    }
}

private struct ListeningBubble: View {
    var text: String
    var body: some View {
        HStack {
            Spacer(minLength: 48)
            HStack(spacing: Theme.Space.s) {
                Image(systemName: "waveform")
                    .foregroundStyle(Theme.Palette.ember)
                Text(text.isEmpty ? "Listening…" : text)
                    .foregroundStyle(Theme.Palette.text2)
            }
            .padding(.horizontal, 14)
            .padding(.vertical, 10)
            .background(Theme.Palette.surface2, in: RoundedRectangle(cornerRadius: 18, style: .continuous))
        }
        .accessibilityLabel("Listening. \(text)")
    }
}

struct SuggestionChips: View {
    var suggestions: [String]
    var onPick: (String) -> Void

    var body: some View {
        ScrollView(.horizontal, showsIndicators: false) {
            HStack(spacing: Theme.Space.s) {
                ForEach(suggestions, id: \.self) { text in
                    Button {
                        Haptics.tick()
                        onPick(text)
                    } label: {
                        Text(text)
                            .font(.subheadline.weight(.medium))
                            .foregroundStyle(Theme.Palette.text)
                            .padding(.horizontal, 14)
                            .frame(minHeight: 36)
                            .background(Theme.Palette.surface, in: Capsule())
                            .overlay(Capsule().strokeBorder(Theme.Palette.line, lineWidth: 1))
                    }
                    .buttonStyle(.plain)
                    .accessibilityHint("Asks Flamy")
                }
            }
            .padding(.horizontal, Theme.Space.l)
        }
    }
}

/// Text field + hold-to-talk mic + "Hey Flamy" toggle.
private struct TalkBar: View {
    @Environment(AppModel.self) private var model
    @Binding var draft: String
    var typing: FocusState<Bool>.Binding
    @State private var holding = false

    var body: some View {
        HStack(spacing: Theme.Space.s) {
            TextField("Message Flamy", text: $draft)
                .focused(typing)
                .submitLabel(.send)
                .onSubmit(send)
                .padding(.horizontal, 14)
                .frame(minHeight: 44)
                .background(Theme.Palette.surface, in: Capsule())
                .overlay(Capsule().strokeBorder(Theme.Palette.line, lineWidth: 1))

            if !draft.isEmpty {
                Button(action: send) {
                    Image(systemName: "arrow.up")
                        .font(.body.weight(.semibold))
                        .foregroundStyle(.white)
                        .frame(width: 44, height: 44)
                        .background(Theme.Palette.ember, in: Circle())
                }
                .accessibilityLabel("Send")
            } else {
                micButton
            }

            Button {
                model.setWakePhrase(!model.settings.wakePhraseEnabled)
                Haptics.tick()
            } label: {
                Image(systemName: model.settings.wakePhraseEnabled ? "ear.fill" : "ear")
                    .font(.body.weight(.medium))
                    .foregroundStyle(model.settings.wakePhraseEnabled ? Theme.Palette.ember : Theme.Palette.text2)
                    .frame(width: 44, height: 44)
                    .background(Theme.Palette.surface2, in: Circle())
            }
            .accessibilityLabel("Hey Flamy listening")
            .accessibilityValue(model.settings.wakePhraseEnabled ? "On" : "Off")
        }
    }

    private var micButton: some View {
        Image(systemName: "mic.fill")
            .font(.body.weight(.semibold))
            .foregroundStyle(holding ? .white : Theme.Palette.text)
            .frame(width: 44, height: 44)
            .background(holding ? Theme.Palette.ember : Theme.Palette.surface2, in: Circle())
            .scaleEffect(holding ? 1.12 : 1)
            .animation(Theme.Motion.snappy, value: holding)
            .gesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { _ in
                        guard !holding else { return }
                        holding = true
                        Haptics.tap()
                        model.listener.beginPushToTalk()
                    }
                    .onEnded { _ in
                        holding = false
                        model.listener.endPushToTalk()
                    }
            )
            .accessibilityLabel("Hold to talk")
            .accessibilityAddTraits(.isButton)
            .accessibilityAction { model.listener.beginCommand() }
    }

    private func send() {
        let text = draft
        draft = ""
        model.brain.hear(text)
    }
}
