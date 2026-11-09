import Foundation

/// Turns what someone said into intents: the offline grammar first, Claude for the rest.
@MainActor
final class Planner {
    struct Result: Sendable {
        var intents: [Intent]
        var reply: String?
        var usedClaude: Bool
    }

    private let parser = IntentParser()
    private let settings: Settings

    init(settings: Settings) {
        self.settings = settings
    }

    var hasClaude: Bool { !(Keychain.read(Keychain.anthropicAccount) ?? "").isEmpty }

    func client() -> ClaudeClient? {
        guard let key = Keychain.read(Keychain.anthropicAccount), !key.isEmpty else { return nil }
        let model = settings.claudeModel.trimmingCharacters(in: .whitespaces)
        return ClaudeClient(apiKey: key, model: model.isEmpty ? Settings.defaultClaudeModel : model,
                            useFallbacks: settings.claudeFallbacks)
    }

    func plan(_ text: String, places: [String], robotSummary: String) async -> Result {
        if let intents = parser.parse(text) {
            return Result(intents: intents, reply: nil, usedClaude: false)
        }
        guard let client = client() else {
            return Result(intents: [], reply: "I didn't catch that. Try \u{201C}come here\u{201D} or \u{201C}check the front door.\u{201D}",
                          usedClaude: false)
        }
        do {
            let plan = try await client.plan(request: text, places: places, robotSummary: robotSummary)
            let intents = plan.steps.compactMap(Self.intent(from:))
            return Result(intents: intents, reply: plan.reply.isEmpty ? nil : plan.reply, usedClaude: true)
        } catch let failure as ClaudeClient.Failure {
            let reply = failure == .offline
                ? "I'm offline, so I only understand simple things like \u{201C}follow me.\u{201D}"
                : "I couldn't work that out: \(failure.localizedDescription.lowercased())."
            return Result(intents: [], reply: reply, usedClaude: true)
        } catch {
            return Result(intents: [], reply: "I couldn't work that out.", usedClaude: true)
        }
    }

    static func intent(from step: ClaudeClient.PlanStep) -> Intent? {
        let arg = step.argument.trimmingCharacters(in: .whitespacesAndNewlines)
        switch step.skill {
        case "stop": return .stop
        case "come_here": return .comeHere
        case "follow_me": return .followMe
        case "look_at_me": return .lookAtMe
        case "turn_around": return .turnAround
        case "go_to": return arg.isEmpty ? nil : .goTo(place: arg)
        case "check":
            // Argument may be "front door: is it locked?" — split place and question.
            let parts = arg.split(separator: ":", maxSplits: 1).map { $0.trimmingCharacters(in: .whitespaces) }
            guard let place = parts.first, !place.isEmpty else { return nil }
            let question = parts.count > 1 ? parts[1] + " Answer JSON {verdict, confidence, reason}" : nil
            return .check(place: place, question: question)
        case "dance": return .dance
        case "emote": return Emote(rawValue: arg.lowercased()).map { .emote($0) }
        case "save_place": return arg.isEmpty ? nil : .savePlace(name: arg.capitalizedFirst)
        case "stand_up": return .arm(true)
        case "sit_down": return .arm(false)
        case "say": return arg.isEmpty ? nil : .say(arg)
        default: return nil
        }
    }
}
