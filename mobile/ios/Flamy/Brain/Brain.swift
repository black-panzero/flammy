import Foundation
import Observation

struct TranscriptEntry: Identifiable, Equatable {
    enum Role: String { case user, flamy }
    let id = UUID()
    var role: Role
    var text: String
    var missionID: Mission.ID?
    let date = Date()
}

/// Flamy's decision-maker: hears requests, plans, runs missions, and keeps the face honest
/// about what is going on.
@MainActor
@Observable
final class Brain {
    enum State: String { case idle, listening, thinking, acting }

    private(set) var state: State = .idle
    private(set) var transcript: [TranscriptEntry] = []

    @ObservationIgnored var onSpeech: (@MainActor (TranscriptEntry.Role, String, Bool) -> Void)?
    @ObservationIgnored var onEmote: (@MainActor (Emote) -> Void)?

    let face: FaceModel
    let missions: MissionRunner
    private let robot: RobotState
    private let link: RobotLink
    private let arbiter: Arbiter
    private let perception: Perception
    private let localization: Localization
    private let places: Places
    private let voice: FlamyVoice
    private let listener: SpeechListener
    private let planner: Planner

    @ObservationIgnored private var loop: Task<Void, Never>?
    @ObservationIgnored private var lastPersonSeen = ContinuousClock.now
    @ObservationIgnored private var lastEmote: Emote = .neutral
    @ObservationIgnored private var lastStatus: FWP1.RobotStatus = .boot

    init(face: FaceModel, missions: MissionRunner, robot: RobotState, link: RobotLink, arbiter: Arbiter,
         perception: Perception, localization: Localization, places: Places, voice: FlamyVoice,
         listener: SpeechListener, planner: Planner) {
        self.face = face
        self.missions = missions
        self.robot = robot
        self.link = link
        self.arbiter = arbiter
        self.perception = perception
        self.localization = localization
        self.places = places
        self.voice = voice
        self.listener = listener
        self.planner = planner
    }

    func makeSkillContext() -> SkillContext {
        let services = SkillContext.Services(
            speak: { [weak self] text in await self?.say(text) },
            emote: { [weak self] emote, duration in
                guard let self else { return }
                if let duration { self.face.flash(emote, for: duration) } else { self.face.activity = emote }
                self.onEmote?(emote)
            },
            claude: { [weak self] in self?.planner.client() },
            peek: { [weak self] side in self?.face.peek = side }
        )
        return SkillContext(robot: robot, link: link, perception: perception, localization: localization,
                            places: places, arbiter: arbiter, services: services)
    }

    func start() {
        guard loop == nil else { return }
        loop = Task { [weak self] in
            while !Task.isCancelled {
                self?.tick()
                try? await Task.sleep(for: .milliseconds(100))
            }
        }
    }

    // MARK: Requests

    /// Something was said or typed to Flamy.
    func hear(_ text: String) {
        let trimmed = text.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return }
        transcript.append(TranscriptEntry(role: .user, text: trimmed))
        onSpeech?(.user, trimmed, true)
        Task { await handle(trimmed) }
    }

    private func handle(_ text: String) async {
        state = .thinking
        face.activity = .thinking
        let summary = "\(robot.status.wireName), battery \(robot.batteryFraction.map { "\(Int($0 * 100))%" } ?? "unknown"), \(link.isConnected ? "connected" : "not connected")"
        let result = await planner.plan(text, places: places.places.map(\.name), robotSummary: summary)
        face.activity = nil

        if result.intents.contains(.stop) {
            stopEverything(reason: "Stopped")
            await say(result.reply ?? "Okay, stopping.")
            return
        }
        if let reply = result.reply { await say(reply) }
        guard !result.intents.isEmpty else { state = .idle; return }

        if result.intents.contains(where: \.moves), !robot.isArmed, link.isConnected {
            await say("I'm sitting down. Arm me in Drive, then ask again.")
            state = .idle
            return
        }
        if result.reply == nil, result.intents.contains(where: \.moves) {
            await say(Self.acknowledgement(for: result.intents))
        }
        state = .acting
        if let id = missions.run(result.intents) {
            if let i = transcript.indices.last { transcript[i].missionID = id }
        }
    }

    func run(_ intents: [Intent]) {
        missions.run(intents)
    }

    /// Long-press on the face, "stop", or Studio: halt motion, keep balancing.
    func stopEverything(reason: String?) {
        missions.cancelAll(reason: reason)
        arbiter.clearAll()
        face.activity = nil
        state = .idle
    }

    /// Motors off. The robot drops if it was balancing, which is the point of an e-stop.
    func emergencyStop() {
        link.estop()
        voice.stop()
    }

    func say(_ text: String) async {
        transcript.append(TranscriptEntry(role: .flamy, text: text))
        onSpeech?(.flamy, text, true)
        face.showBubble(text)
        await voice.say(text)
        face.hideBubble()
    }

    func greet() {
        Task { await say("Hi, I'm Flamy.") }
    }

    // MARK: Listening hooks

    func didWake() {
        state = .listening
        face.activity = .listening
        Haptics.tap()
    }

    func listeningEnded() {
        if state == .listening { state = .idle }
        if face.activity == .listening { face.activity = nil }
    }

    // MARK: 10 Hz face / mood loop

    private func tick() {
        face.gaze = perception.gazeTarget
        face.acceleration = robot.acceleration
        face.listeningLevel = listener.level
        face.isFallen = robot.isFallen

        if perception.primaryPerson != nil || perception.freshUserFace != nil { lastPersonSeen = .now }
        let alone = ContinuousClock.now - lastPersonSeen > .seconds(180)

        var mood: Emote = .neutral
        if robot.isEstopped { mood = .sad }
        else if robot.faults.contains(.lowBattery) || (robot.batteryFraction ?? 1) < 0.12 { mood = .sleepy }
        else if alone, !missions.isBusy { mood = .sleepy }
        else if arbiter.activeSource == .manual || arbiter.activeSource == .studio { mood = .focused }
        face.mood = mood

        if listener.isListening, face.activity != .listening {
            face.activity = .listening
            state = .listening
        } else if !listener.isListening, face.activity == .listening, state == .listening {
            listeningEnded()
        }
        if state == .acting, !missions.isBusy { state = .idle; face.activity = nil }

        // React to robot state changes once.
        let status = robot.status
        if status != lastStatus {
            if status == .balancing, lastStatus == .armedWait { face.flash(.happy, for: .seconds(1.5)) }
            if status == .estop { face.flash(.surprised, for: .seconds(1)); stopEverything(reason: "Emergency stop") }
            if status == .fallen { stopEverything(reason: "I fell over") }
            lastStatus = status
        }

        if face.emote != lastEmote {
            lastEmote = face.emote
            onEmote?(face.emote)
        }
    }

    private static func acknowledgement(for intents: [Intent]) -> String {
        switch intents.first {
        case .comeHere: "Coming."
        case .followMe: "Okay, I'll follow you."
        case .lookAtMe: "Looking."
        case .turnAround: "Turning around."
        case .goTo(let place): "Heading to \(place)."
        case .check(let place, _): "I'll go and check \(place)."
        case .dance: "Watch this."
        default: "Okay."
        }
    }
}
