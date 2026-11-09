import Foundation
import Observation

/// Runs a plan (a list of intents) as one cancellable Task, publishing step updates for the
/// Talk cards and Studio. One mission at a time: a new one replaces the current. ESTOP and
/// "stop" cancel everything immediately.
@MainActor
@Observable
final class MissionRunner {
    private(set) var missions: [Mission] = []
    private(set) var activeID: Mission.ID?

    @ObservationIgnored var onUpdate: (@MainActor (Mission) -> Void)?
    @ObservationIgnored private var task: Task<Void, Never>?
    @ObservationIgnored private var context: SkillContext?

    var active: Mission? { missions.first { $0.id == activeID } }
    var isBusy: Bool { active?.isActive == true }

    func attach(_ context: SkillContext) {
        self.context = context
    }

    @discardableResult
    func run(_ intents: [Intent], title: String? = nil) -> Mission.ID? {
        guard let ctx = context, !intents.isEmpty else { return nil }
        cancelAll(reason: nil)
        let showsCard = intents.contains { $0.moves || $0.isSavePlace }
        var mission = Mission(title: title ?? intents.map(\.title).joined(separator: ", then "), showsCard: showsCard)
        mission.steps = intents.flatMap(Self.steps(for:))
        missions.append(mission)
        if missions.count > 30 { missions.removeFirst(missions.count - 30) }
        activeID = mission.id
        let id = mission.id
        task = Task { [weak self] in
            await self?.execute(intents, missionID: id, ctx: ctx)
        }
        return id
    }

    /// Cancel the running mission (ESTOP, "stop", a new mission).
    func cancelAll(reason: String?) {
        task?.cancel()
        task = nil
        context?.release()
        if let id = activeID, let i = index(id), missions[i].isActive {
            missions[i].status = .aborted
            for s in missions[i].steps.indices where missions[i].steps[s].status == .running || missions[i].steps[s].status == .pending {
                missions[i].steps[s].status = .skipped
            }
            if let reason { missions[i].report = MissionReport(text: reason) }
            publish(i)
        }
    }

    // MARK: Execution

    private func execute(_ intents: [Intent], missionID: Mission.ID, ctx: SkillContext) async {
        guard let i = index(missionID) else { return }
        missions[i].status = .running
        publish(i)
        var stepIndex = 0
        do {
            for intent in intents {
                try Task.checkCancellation()
                let count = Self.steps(for: intent).count
                try await perform(intent, ctx: ctx, missionID: missionID, firstStep: stepIndex)
                stepIndex += count
            }
            ctx.release()
            finish(missionID, status: .done, report: nil)
        } catch is CancellationError {
            // cancelAll() already released the drive; a newer mission may own it by now.
        } catch let error as MissionError {
            guard !Task.isCancelled, error != .cancelled else { return }
            ctx.release()
            finish(missionID, status: .failed, report: MissionReport(text: error.localizedDescription))
            await ctx.services.speak(error.localizedDescription + ".")
        } catch {
            guard !Task.isCancelled else { return }
            ctx.release()
            finish(missionID, status: .failed, report: MissionReport(text: error.localizedDescription))
        }
    }

    private func perform(_ intent: Intent, ctx: SkillContext, missionID: Mission.ID, firstStep: Int) async throws {
        func mark(_ offset: Int, _ status: MissionStep.Status, _ label: String? = nil) {
            setStep(missionID, firstStep + offset, status, label)
        }
        mark(0, .running)
        switch intent {
        case .stop:
            ctx.halt()
        case .comeHere:
            try ctx.requireReady(); try await Skills.comeHere(ctx)
        case .followMe:
            try ctx.requireReady(); try await Skills.followMe(ctx)
        case .lookAtMe:
            try ctx.requireReady(); try await Skills.lookAtMe(ctx)
        case .turnAround:
            try ctx.requireReady(); try await Skills.turnAround(ctx)
        case .dance:
            try ctx.requireReady(); try await Skills.dance(ctx)
        case .goTo(let name):
            guard let place = ctx.places.find(name) else {
                throw MissionError.failed("I don't know where \(name) is yet. Save it in Places first")
            }
            try ctx.requireReady()
            ctx.services.emote(.focused, nil)
            try await Skills.goTo(ctx, place: place)
            ctx.services.emote(.happy, .seconds(1.5))
        case .check(let name, let question):
            try await check(name, question: question, ctx: ctx, mark: mark)
            return
        case .emote(let e):
            ctx.services.emote(e, .seconds(4))
            try await Task.sleep(for: .seconds(1))
        case .say(let text):
            await ctx.services.speak(text)
        case .arm(let on):
            ctx.link.arm(on)
            try await Task.sleep(for: .milliseconds(800))
        case .battery:
            let text: String = if let f = ctx.robot.batteryFraction {
                "My battery is at \(Int(f * 100)) percent, \(String(format: "%.1f", ctx.robot.batteryVolts)) volts."
            } else {
                "I can't feel my battery right now."
            }
            await ctx.services.speak(text)
        case .savePlace(let name):
            let saved = await ctx.places.save(name: name, localization: ctx.localization, perception: ctx.perception)
            guard saved != nil else { throw MissionError.failed("I couldn't tell where I am, so I didn't save that") }
            await ctx.services.speak("Got it. This is \(name).")
        }
        mark(0, .done)
    }

    /// check <place>: go there, take 3 photos, ask Claude, come back, report with the photo.
    private func check(_ name: String, question: String?, ctx: SkillContext,
                       mark: (Int, MissionStep.Status, String?) -> Void) async throws {
        guard let place = ctx.places.find(name) else {
            throw MissionError.failed("I don't know where \(name) is yet. Save it in Places first")
        }
        try ctx.requireReady()
        let homeFrame = place.frame
        let home = ctx.pose(in: homeFrame)

        ctx.services.emote(.focused, nil)
        try await Skills.goTo(ctx, place: place)   // camera-first: the camera arrives looking at it
        mark(0, .done, nil)

        mark(1, .running, nil)
        var photos: [Data] = []
        for _ in 0..<3 {
            try await ctx.wait(.milliseconds(600))
            if let jpeg = await ctx.perception.capturePhoto() { photos.append(jpeg) }
        }
        guard !photos.isEmpty else { throw MissionError.failed("My camera didn't give me a picture") }
        mark(1, .done, nil)

        mark(2, .running, nil)
        ctx.services.emote(.thinking, nil)
        var verdict: ClaudeClient.Verdict?
        var note: String?
        if let client = ctx.services.claude() {
            do {
                verdict = try await client.judge(images: photos, question: CheckQuestion.question(for: place.name, custom: question))
                mark(2, .done, nil)
            } catch {
                note = error.localizedDescription
                mark(2, .failed, nil)
            }
        } else {
            note = "Add a Claude API key in Robot settings so I can judge photos"
            mark(2, .skipped, nil)
        }
        try Task.checkCancellation()

        mark(3, .running, nil)
        if let home {
            ctx.services.emote(.focused, nil)
            // Camera-first back home, then restore the starting heading: the face toward you.
            try await Skills.goTo(ctx, target: home, frame: homeFrame, label: "you", alignYaw: true)
        }
        // Find the person with the face (front camera when screen-forward) before reporting.
        do {
            try await Skills.lookAtMe(ctx, timeout: .seconds(6))
        } catch MissionError.failed(_) {
            ctx.halt()   // nobody in view: report anyway
        }
        mark(3, .done, nil)

        let spoken: String
        if let verdict {
            spoken = "The \(place.name.lowercased()) is \(verdict.verdict.lowercased()). I'm \(Int((verdict.confidence * 100).rounded())) percent sure. \(verdict.reason)"
            ctx.services.emote(.happy, .seconds(2))
        } else {
            spoken = "I took photos of the \(place.name.lowercased()), but I couldn't judge them. \(note ?? "")"
            ctx.services.emote(.sad, .seconds(2))
        }
        report(ctx: ctx, text: verdict?.reason ?? note ?? "", verdict: verdict, photo: photos.last)
        mark(4, .done, nil)
        await ctx.services.speak(spoken)
    }

    // MARK: Bookkeeping

    private static func steps(for intent: Intent) -> [MissionStep] {
        switch intent {
        case .check(let place, _):
            [MissionStep(label: "Going to \(place)"), MissionStep(label: "Taking 3 photos"),
             MissionStep(label: "Looking closely"), MissionStep(label: "Coming back"), MissionStep(label: "Reporting")]
        default:
            [MissionStep(label: intent.title)]
        }
    }

    private func report(ctx: SkillContext, text: String, verdict: ClaudeClient.Verdict?, photo: Data?) {
        guard let id = activeID, let i = index(id) else { return }
        missions[i].report = MissionReport(text: text, verdict: verdict?.verdict, confidence: verdict?.confidence, photo: photo)
        publish(i)
    }

    private func setStep(_ id: Mission.ID, _ step: Int, _ status: MissionStep.Status, _ label: String?) {
        guard let i = index(id), missions[i].steps.indices.contains(step) else { return }
        missions[i].steps[step].status = status
        if let label { missions[i].steps[step].label = label }
        publish(i)
    }

    private func finish(_ id: Mission.ID, status: Mission.Status, report: MissionReport?) {
        guard let i = index(id), missions[i].isActive else { return }
        missions[i].status = status
        if let report, missions[i].report == nil { missions[i].report = report }
        if status == .done {
            for s in missions[i].steps.indices where missions[i].steps[s].status == .running { missions[i].steps[s].status = .done }
        }
        publish(i)
    }

    private func index(_ id: Mission.ID) -> Int? { missions.firstIndex { $0.id == id } }

    private func publish(_ i: Int) { onUpdate?(missions[i]) }
}
