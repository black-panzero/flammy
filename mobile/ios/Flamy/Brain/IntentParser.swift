import Foundation

/// Offline, on-device grammar for Flamy's skills. Handles the everyday phrasings; anything it
/// can't parse confidently goes to the Planner (Claude) when online, or gets a gentle hint.
struct IntentParser {
    private typealias Build = (_ capture: String?, _ whole: String) -> Intent?

    private struct Rule {
        let regex: Regex<AnyRegexOutput>
        let build: Build
    }

    private let rules: [Rule]

    init() {
        func rule(_ pattern: String, _ build: @escaping Build) -> Rule? {
            guard let regex = try? Regex(pattern).ignoresCase() else {
                assertionFailure("bad intent pattern \(pattern)")
                return nil
            }
            return Rule(regex: regex, build: build)
        }
        let place = "(?:the |my |our )?(.+?)"
        let candidates: [Rule?] = [
            rule(#"^(?:stop|halt|freeze|stay|wait|enough|cancel)\b.*"#) { _, _ in .stop },
            rule(#"^(?:come|get) (?:here|over here|to me|over)\b.*"#) { _, _ in .comeHere },
            rule(#"^follow (?:me|along)\b.*"#) { _, _ in .followMe },
            rule(#"^(?:look at me|face me|look here|over here|look this way)\b.*"#) { _, _ in .lookAtMe },
            rule(#"^(?:turn|spin) around\b.*|^about face\b.*"#) { _, _ in .turnAround },
            rule(#"^(?:do a )?(?:dance|wiggle|boogie|party)\b.*"#) { _, _ in .dance },
            rule(#"^is \#(place) (open|closed|shut|ajar|locked)\??$"#) { capture, whole in
                capture.map { .check(place: $0, question: CheckQuestion.question(for: $0, custom: nil)) }
            },
            rule(#"^(?:go and |please )?(?:check|check on|inspect|look at|see if|have a look at) \#(place)(?: is (?:open|closed|ok|okay))?\??$"#) { capture, _ in
                capture.map { .check(place: $0, question: nil) }
            },
            rule(#"^(?:remember|save|mark) (?:this|here|this spot|this place) as \#(place)$"#) { capture, _ in
                capture.map { .savePlace(name: $0.capitalizedFirst) }
            },
            rule(#"^this is \#(place)$"#) { capture, _ in capture.map { .savePlace(name: $0.capitalizedFirst) } },
            rule(#"^(?:go|drive|head|move|roll|take me) (?:back )?to \#(place)$"#) { capture, _ in
                capture.map { .goTo(place: $0) }
            },
            rule(#"^(?:stand up|wake up|balance|get up)\b.*"#) { _, _ in .arm(true) },
            rule(#"^(?:sit down|go to sleep|rest|power down|lie down)\b.*"#) { _, _ in .arm(false) },
            rule(#"^(?:be |look |act )?(happy|sad|sleepy|surprised|curious|focused)\b.*"#) { capture, _ in
                capture.flatMap { Emote(rawValue: $0.lowercased()) }.map { .emote($0) }
            },
            rule(#"^(?:i love you|love you|good (?:boy|girl|robot|job))\b.*"#) { _, _ in .emote(.love) },
            rule(#"^(?:how(?:'s| is) (?:your|the) battery|battery|how much (?:power|battery))\b.*"#) { _, _ in .battery },
            rule(#"^(?:hi|hello|hey|good morning|good evening)\b.*"#) { _, _ in .say("Hi! I'm here.") },
        ]
        rules = candidates.compactMap { $0 }
    }

    /// Returns `nil` when nothing matched (send to the planner).
    func parse(_ text: String) -> [Intent]? {
        let clauses = Self.clauses(of: text)
        guard !clauses.isEmpty else { return nil }
        var intents: [Intent] = []
        for clause in clauses {
            guard let intent = match(clause) else { return nil }   // all-or-nothing: no half plans
            intents.append(intent)
        }
        return intents
    }

    private func match(_ clause: String) -> Intent? {
        for rule in rules {
            guard let m = try? rule.regex.wholeMatch(in: clause) else { continue }
            let capture = m.output.count > 1 ? m.output[1].substring.map { String($0).trimmingCharacters(in: .whitespaces) } : nil
            if let intent = rule.build(capture?.isEmpty == true ? nil : capture, clause) { return intent }
        }
        return nil
    }

    /// "Hey Flamy, go to the kitchen and then come back" → ["go to the kitchen", "come back"].
    static func clauses(of text: String) -> [String] {
        var t = text.lowercased()
            .replacingOccurrences(of: "’", with: "'")
            .trimmingCharacters(in: .whitespacesAndNewlines.union(.punctuationCharacters))
        for prefix in ["hey flamy", "ok flamy", "okay flamy", "flamy", "please", "can you", "could you", "would you"] {
            if t.hasPrefix(prefix) {
                t = String(t.dropFirst(prefix.count)).trimmingCharacters(in: .whitespaces.union(.punctuationCharacters))
            }
        }
        t = t.replacingOccurrences(of: " please", with: "")
        let separators = [", and then ", " and then ", ", then ", " then ", ". "]
        var parts = [t]
        for sep in separators {
            parts = parts.flatMap { $0.components(separatedBy: sep) }
        }
        return parts
            .map { $0.trimmingCharacters(in: .whitespaces.union(.punctuationCharacters)) }
            .map { $0 == "come back" || $0 == "come home" ? "come here" : $0 }
            .filter { !$0.isEmpty }
    }
}

extension String {
    var capitalizedFirst: String { prefix(1).uppercased() + dropFirst() }
}
