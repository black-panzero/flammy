import AVFoundation
import Foundation
import Observation
import os
import Speech

/// Speech in: push-to-talk, and an always-listening "Hey Flamy" mode that watches the partial
/// transcript for the wake phrase. Recognition runs on-device whenever the locale supports it.
///
/// Audio taps and recognition callbacks arrive on audio / background threads, so they are
/// built in `nonisolated` helpers and hand plain `Sendable` values to the main actor.
@MainActor
@Observable
final class SpeechListener {
    enum Mode: Equatable { case off, pushToTalk, wakeWatch, command }

    private(set) var mode: Mode = .off
    private(set) var partial = ""
    /// 0…1 input level for the face's listening ring.
    private(set) var level: Double = 0
    private(set) var authorized = false
    private(set) var onDevice = false
    private(set) var lastError: String?

    /// A finished utterance meant for Flamy (wake phrase already stripped).
    @ObservationIgnored var onUtterance: (@MainActor (String) -> Void)?
    @ObservationIgnored var onWake: (@MainActor () -> Void)?
    @ObservationIgnored var onPartial: (@MainActor (String) -> Void)?

    @ObservationIgnored private let recognizer = SFSpeechRecognizer(locale: Locale(identifier: "en-US"))
    @ObservationIgnored private let engine = AVAudioEngine()
    @ObservationIgnored private var request: SFSpeechAudioBufferRecognitionRequest?
    @ObservationIgnored private var task: SFSpeechRecognitionTask?
    @ObservationIgnored private var silenceTimer: Task<Void, Never>?
    @ObservationIgnored private var restartTimer: Task<Void, Never>?
    @ObservationIgnored private var suspendedForSpeech = false
    @ObservationIgnored private var generation = 0

    var wakeWordEnabled = false {
        didSet {
            if wakeWordEnabled { startWakeWatch() } else if mode == .wakeWatch { stopAll() }
        }
    }

    var isListening: Bool { mode == .pushToTalk || mode == .command }

    // MARK: Permissions

    func requestAuthorization() async -> Bool {
        let speech = await Self.requestSpeechAuthorization()
        let mic = await AVAudioApplication.requestRecordPermission()
        authorized = speech && mic
        return authorized
    }

    // MARK: Modes

    /// Hold-to-talk began (Talk tab / double tap on the face).
    func beginCommand() {
        guard authorized else {
            Task { if await requestAuthorization() { beginCommand() } }
            return
        }
        stopRecognition()
        mode = .command
        startRecognition()
        armSilenceTimer(seconds: 6)    // nothing said: give up quietly
    }

    func beginPushToTalk() {
        guard authorized else {
            Task { _ = await requestAuthorization() }
            return
        }
        stopRecognition()
        mode = .pushToTalk
        startRecognition()
    }

    /// Push-to-talk released: the final result arrives shortly after `endAudio()`.
    func endPushToTalk() {
        guard mode == .pushToTalk else { return }
        request?.endAudio()
        armSilenceTimer(seconds: 1.5)
    }

    func startWakeWatch() {
        guard wakeWordEnabled, !suspendedForSpeech else { return }
        guard authorized else {
            Task { if await requestAuthorization() { startWakeWatch() } }
            return
        }
        guard mode == .off else { return }
        mode = .wakeWatch
        startRecognition()
    }

    func stopAll() {
        stopRecognition()
        mode = .off
        partial = ""
        level = 0
    }

    /// Flamy is speaking: stop listening so it doesn't hear itself, then resume.
    func setFlamySpeaking(_ speaking: Bool) {
        suspendedForSpeech = speaking
        if speaking {
            if mode == .wakeWatch { stopAll() }
        } else if wakeWordEnabled, mode == .off {
            Task {
                try? await Task.sleep(for: .milliseconds(300))
                startWakeWatch()
            }
        }
    }

    // MARK: Recognition

    private func startRecognition() {
        guard let recognizer, recognizer.isAvailable else {
            lastError = "Speech recognition isn't available right now"
            mode = .off
            return
        }
        do {
            let session = AVAudioSession.sharedInstance()
            try session.setCategory(.playAndRecord, mode: .default, options: [.defaultToSpeaker, .duckOthers])
            try session.setActive(true, options: .notifyOthersOnDeactivation)
        } catch {
            lastError = "Couldn't use the microphone"
            mode = .off
            return
        }

        let request = SFSpeechAudioBufferRecognitionRequest()
        request.shouldReportPartialResults = true
        onDevice = recognizer.supportsOnDeviceRecognition
        request.requiresOnDeviceRecognition = onDevice
        request.taskHint = .dictation
        request.contextualStrings = ["Hey Flamy", "Flamy", "front door", "follow me", "come here"]
        self.request = request
        partial = ""
        generation += 1
        let generation = self.generation

        let input = engine.inputNode
        let format = input.outputFormat(forBus: 0)
        guard format.sampleRate > 0 else {
            lastError = "No microphone input"
            mode = .off
            return
        }
        input.removeTap(onBus: 0)
        Self.installTap(on: input, format: format, request: request, ref: WeakRef(self), generation: generation)
        engine.prepare()
        do {
            try engine.start()
        } catch {
            lastError = "Microphone didn't start"
            stopRecognition()
            mode = .off
            return
        }
        task = Self.makeTask(recognizer: recognizer, request: request, ref: WeakRef(self), generation: generation)

        // On-device recognition has no hard limit, but long tasks drift; recycle every 50 s.
        restartTimer?.cancel()
        if mode == .wakeWatch {
            restartTimer = Task { [weak self] in
                try? await Task.sleep(for: .seconds(50))
                guard let self, self.mode == .wakeWatch, !Task.isCancelled else { return }
                self.stopRecognition()
                self.mode = .off
                self.startWakeWatch()
            }
        }
    }

    private func stopRecognition() {
        generation += 1
        silenceTimer?.cancel()
        restartTimer?.cancel()
        if engine.isRunning { engine.stop() }
        engine.inputNode.removeTap(onBus: 0)
        request?.endAudio()
        task?.cancel()
        task = nil
        request = nil
    }

    private nonisolated static func installTap(on input: AVAudioInputNode, format: AVAudioFormat,
                                               request: SFSpeechAudioBufferRecognitionRequest,
                                               ref: WeakRef<SpeechListener>, generation: Int) {
        nonisolated(unsafe) let request = request
        let counter = OSAllocatedUnfairLock(initialState: 0)
        input.installTap(onBus: 0, bufferSize: 1024, format: format) { buffer, _ in
            request.append(buffer)
            let frames = counter.withLock { count -> Int in
                count += 1
                return count
            }
            guard frames % 4 == 0, let channel = buffer.floatChannelData?[0] else { return }
            let n = Int(buffer.frameLength)
            guard n > 0 else { return }
            var sum: Float = 0
            for i in 0..<n { sum += channel[i] * channel[i] }
            let rms = sqrt(sum / Float(n))
            let level = Double(min(1, max(0, (20 * log10(max(rms, 1e-6)) + 50) / 40)))
            Task { @MainActor in ref.object?.receive(level: level, generation: generation) }
        }
    }

    /// Built outside the main actor: the handler runs on an arbitrary queue.
    private nonisolated static func requestSpeechAuthorization() async -> Bool {
        await withCheckedContinuation { (continuation: CheckedContinuation<Bool, Never>) in
            SFSpeechRecognizer.requestAuthorization { status in
                continuation.resume(returning: status == .authorized)
            }
        }
    }

    private nonisolated static func makeTask(recognizer: SFSpeechRecognizer,
                                             request: SFSpeechAudioBufferRecognitionRequest,
                                             ref: WeakRef<SpeechListener>, generation: Int) -> SFSpeechRecognitionTask {
        recognizer.recognitionTask(with: request) { result, error in
            let text = result?.bestTranscription.formattedString
            let isFinal = result?.isFinal ?? false
            let failed = error != nil && result == nil
            Task { @MainActor in
                ref.object?.receive(text: text, isFinal: isFinal, failed: failed, generation: generation)
            }
        }
    }

    private func receive(level new: Double, generation: Int) {
        guard generation == self.generation else { return }
        level += (new - level) * 0.5
    }

    private func receive(text: String?, isFinal: Bool, failed: Bool, generation: Int) {
        guard generation == self.generation else { return }
        if let text { handle(text, isFinal: isFinal) }
        if failed || isFinal { finishTask(final: text) }
    }

    private func handle(_ text: String, isFinal: Bool) {
        switch mode {
        case .wakeWatch:
            if let range = WakePhrase.match(in: text) {
                mode = .command
                onWake?()
                partial = String(text[range.upperBound...]).trimmingCharacters(in: .whitespacesAndNewlines.union(.punctuationCharacters))
                onPartial?(partial)
                armSilenceTimer(seconds: 4)
            }
        case .command:
            // Indices don't carry across partial transcripts, so re-find the wake phrase each time.
            if let range = WakePhrase.match(in: text) {
                partial = String(text[range.upperBound...]).trimmingCharacters(in: .whitespacesAndNewlines.union(.punctuationCharacters))
            } else {
                partial = text
            }
            onPartial?(partial)
            armSilenceTimer(seconds: partial.isEmpty ? 4 : 1.2)
        case .pushToTalk:
            partial = text
            onPartial?(partial)
        case .off:
            break
        }
    }

    /// End of an utterance: deliver it, then go back to watching for the wake phrase.
    private func finishTask(final text: String?) {
        let wasCommand = mode == .command || mode == .pushToTalk
        let utterance = partial.trimmingCharacters(in: .whitespacesAndNewlines)
        stopRecognition()
        mode = .off
        partial = ""
        level = 0
        if wasCommand, !utterance.isEmpty { onUtterance?(utterance) }
        if wakeWordEnabled, !suspendedForSpeech {
            Task {
                try? await Task.sleep(for: .milliseconds(400))
                startWakeWatch()
            }
        }
    }

    private func armSilenceTimer(seconds: Double) {
        silenceTimer?.cancel()
        let generation = self.generation
        silenceTimer = Task { [weak self] in
            try? await Task.sleep(for: .seconds(seconds))
            guard !Task.isCancelled, let self, self.generation == generation else { return }
            self.finishTask(final: nil)
        }
    }
}
