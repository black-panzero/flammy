import AVFoundation
import Foundation
import Observation

/// Flamy's speaking voice: the best installed English voice, pitched up a little.
@MainActor
@Observable
final class FlamyVoice: NSObject {
    private(set) var isSpeaking = false
    /// The sentence currently being spoken (drives the face's speech bubble).
    private(set) var currentText: String?

    @ObservationIgnored var onSpeakingChanged: (@MainActor (Bool) -> Void)?

    @ObservationIgnored private let synthesizer = AVSpeechSynthesizer()
    @ObservationIgnored private var voice: AVSpeechSynthesisVoice?
    @ObservationIgnored private var waiters: [CheckedContinuation<Void, Never>] = []

    override init() {
        super.init()
        synthesizer.delegate = self
        voice = Self.pickVoice()
    }

    /// Premium > enhanced > default; prefer warm, clear voices when installed.
    private static func pickVoice() -> AVSpeechSynthesisVoice? {
        let preferred = ["Zoe", "Ava", "Evan", "Samantha", "Nicky"]
        let english = AVSpeechSynthesisVoice.speechVoices().filter { $0.language.hasPrefix("en") }
        func rank(_ v: AVSpeechSynthesisVoice) -> Int {
            let quality = switch v.quality {
            case .premium: 300
            case .enhanced: 200
            default: 100
            }
            let nameBonus = preferred.firstIndex { v.name.hasPrefix($0) }.map { 50 - $0 * 5 } ?? 0
            let localeBonus = v.language == Locale.current.identifier.replacingOccurrences(of: "_", with: "-") ? 20 : 0
            return quality + nameBonus + localeBonus
        }
        return english.max { rank($0) < rank($1) } ?? AVSpeechSynthesisVoice(language: "en-US")
    }

    /// Speak and wait until finished (or interrupted).
    func say(_ text: String) async {
        let trimmed = text.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return }
        let utterance = AVSpeechUtterance(string: trimmed)
        utterance.voice = voice
        utterance.pitchMultiplier = 1.18
        utterance.rate = AVSpeechUtteranceDefaultSpeechRate * 1.02
        utterance.preUtteranceDelay = 0.05
        // A robot should be heard even with the silent switch on. If the listener already set
        // play-and-record (speaker output), keep it; otherwise use spoken-audio playback.
        let session = AVAudioSession.sharedInstance()
        if session.category != .playAndRecord {
            try? session.setCategory(.playback, mode: .spokenAudio, options: [.duckOthers])
            try? session.setActive(true)
        }
        currentText = trimmed
        setSpeaking(true)
        await withCheckedContinuation { continuation in
            waiters.append(continuation)
            synthesizer.speak(utterance)
        }
    }

    func stop() {
        synthesizer.stopSpeaking(at: .immediate)
    }

    private func setSpeaking(_ on: Bool) {
        guard isSpeaking != on else { return }
        isSpeaking = on
        onSpeakingChanged?(on)
    }

    fileprivate func finished() {
        // AVSpeechSynthesizer queues utterances; resume the oldest waiter per finished utterance.
        if !waiters.isEmpty { waiters.removeFirst().resume() }
        if !synthesizer.isSpeaking {
            setSpeaking(false)
            currentText = nil
            waiters.forEach { $0.resume() }
            waiters.removeAll()
        }
    }
}

extension FlamyVoice: AVSpeechSynthesizerDelegate {
    // The delegate queue isn't documented, so hop explicitly instead of assuming main.
    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didFinish utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in self?.finished() }
    }

    nonisolated func speechSynthesizer(_ synthesizer: AVSpeechSynthesizer, didCancel utterance: AVSpeechUtterance) {
        Task { @MainActor [weak self] in self?.finished() }
    }
}
