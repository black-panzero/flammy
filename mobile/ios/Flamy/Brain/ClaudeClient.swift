import Foundation

/// Raw-HTTP client for the Claude Messages API (there is no official Swift SDK).
///
/// - `anthropic-version: 2026-10-21`; no sampling params (they are rejected on current models).
/// - Default model `claude-opus-5-5` (effort low for snappy replies), configurable in Robot ▸ Claude.
/// - Forced `tool_choice` is a 400 on Opus 5.5 / Sonnet 5.5, so the planner uses `auto` + `strict: true`
///   and the system prompt names the tool; the vision check uses structured outputs instead.
/// - `fallbacks: "default"` (beta `server-side-fallback-2026-07-01`) re-runs a safety-declined
///   request server-side; `stop_reason == "refusal"` is still handled.
struct ClaudeClient: Sendable {
    struct Verdict: Sendable, Equatable {
        var verdict: String
        var confidence: Double
        var reason: String
    }

    struct PlanStep: Sendable, Equatable {
        var skill: String
        var argument: String
    }

    struct Plan: Sendable, Equatable {
        var reply: String
        var steps: [PlanStep]
    }

    enum Failure: LocalizedError, Equatable {
        case noKey, badKey, rateLimited, overloaded, refused, http(Int, String), malformed, offline

        var errorDescription: String? {
            switch self {
            case .noKey: "No Claude API key set"
            case .badKey: "The Claude API key was rejected"
            case .rateLimited: "Claude is rate limiting requests"
            case .overloaded: "Claude is busy right now"
            case .refused: "Claude declined that request"
            case .http(let code, let message): "Claude error \(code): \(message)"
            case .malformed: "Couldn't read Claude's answer"
            case .offline: "I'm offline"
            }
        }
    }

    static let skills = ["stop", "come_here", "follow_me", "look_at_me", "turn_around", "go_to",
                         "check", "dance", "emote", "save_place", "stand_up", "sit_down", "say"]

    var apiKey: String
    var model: String
    var useFallbacks: Bool

    private static let endpoint = URL(string: "https://api.anthropic.com/v1/messages")

    // MARK: Planner

    func plan(request text: String, places: [String], robotSummary: String) async throws -> Plan {
        let system = """
        You are the planner inside Flamy, a small two-wheeled self-balancing home robot whose face \
        is an iPhone. Turn the user's request into a short plan of Flamy's skills by calling the \
        run_plan tool. Always answer by calling run_plan, even to just reply.
        Skills (argument in brackets, "" when unused):
        stop · come_here · follow_me · look_at_me · turn_around · go_to [place name] · \
        check [place name; ask a visual question about it] · dance · \
        emote [neutral|happy|curious|focused|surprised|sleepy|sad|love] · save_place [name for here] · \
        stand_up · sit_down · say [short sentence].
        Only use places from this list for go_to/check: \(places.isEmpty ? "(none saved yet)" : places.joined(separator: ", ")).
        If the request needs an unknown place, reply asking the user to save it first and return no steps.
        Keep `reply` to one friendly sentence in Flamy's voice (warm, brief, no emoji).
        Robot status: \(robotSummary)
        """
        let tool: [String: Any] = [
            "name": "run_plan",
            "description": "Run a sequence of Flamy skills and say a one-sentence reply.",
            "strict": true,
            "input_schema": [
                "type": "object",
                "additionalProperties": false,
                "required": ["reply", "steps"],
                "properties": [
                    "reply": ["type": "string", "description": "What Flamy says aloud."],
                    "steps": [
                        "type": "array",
                        "items": [
                            "type": "object",
                            "additionalProperties": false,
                            "required": ["skill", "argument"],
                            "properties": [
                                "skill": ["type": "string", "enum": Self.skills],
                                "argument": ["type": "string"],
                            ],
                        ],
                    ],
                ],
            ],
        ]
        let body: [String: Any] = [
            "model": model,
            "max_tokens": 1024,
            "output_config": ["effort": "low"],
            "system": system,
            "tools": [tool],
            "tool_choice": ["type": "auto"],
            "messages": [["role": "user", "content": text]],
        ]
        let response = try await send(body, timeout: 30)
        let content = response["content"] as? [[String: Any]] ?? []
        if let use = content.first(where: { $0.string("type") == "tool_use" && $0.string("name") == "run_plan" }),
           let input = use["input"] as? [String: Any] {
            let steps = (input["steps"] as? [[String: Any]] ?? []).compactMap { step -> PlanStep? in
                guard let skill = step.string("skill") else { return nil }
                return PlanStep(skill: skill, argument: step.string("argument") ?? "")
            }
            return Plan(reply: input.string("reply") ?? "", steps: steps)
        }
        let text = content.filter { $0.string("type") == "text" }.compactMap { $0.string("text") }.joined(separator: " ")
        guard !text.isEmpty else { throw Failure.malformed }
        return Plan(reply: text, steps: [])
    }

    // MARK: Vision check

    func judge(images: [Data], question: String) async throws -> Verdict {
        var content: [[String: Any]] = images.map {
            ["type": "image", "source": ["type": "base64", "media_type": "image/jpeg", "data": $0.base64EncodedString()]]
        }
        content.append(["type": "text", "text": """
        These are \(images.count) photos taken a moment apart by a small home robot's camera, about 30 cm \
        above the floor. \(question)
        Use `verdict` for a one- or two-word answer (for a door: open, closed or ajar; "unknown" if \
        you can't tell), `confidence` from 0 to 1, and `reason` for one short sentence.
        """])
        let schema: [String: Any] = [
            "type": "object",
            "additionalProperties": false,
            "required": ["verdict", "confidence", "reason"],
            "properties": [
                "verdict": ["type": "string"],
                "confidence": ["type": "number"],
                "reason": ["type": "string"],
            ],
        ]
        let body: [String: Any] = [
            "model": model,
            "max_tokens": 1024,
            "output_config": ["effort": "low", "format": ["type": "json_schema", "schema": schema]],
            "messages": [["role": "user", "content": content]],
        ]
        let response = try await send(body, timeout: 60)
        let text = (response["content"] as? [[String: Any]] ?? [])
            .filter { $0.string("type") == "text" }.compactMap { $0.string("text") }.joined()
        guard let data = text.data(using: .utf8), let json = JSON.object(data) else { throw Failure.malformed }
        return Verdict(verdict: json.string("verdict") ?? "unknown",
                       confidence: (json.double("confidence") ?? 0).clamped(to: 0...1),
                       reason: json.string("reason") ?? "")
    }

    // MARK: Transport

    private func send(_ body: [String: Any], timeout: TimeInterval) async throws -> [String: Any] {
        guard !apiKey.isEmpty else { throw Failure.noKey }
        guard let url = Self.endpoint else { throw Failure.malformed }
        var payload = body
        if useFallbacks { payload["fallbacks"] = "default" }
        guard let data = JSON.data(payload) else { throw Failure.malformed }

        var request = URLRequest(url: url, timeoutInterval: timeout)
        request.httpMethod = "POST"
        request.httpBody = data
        request.setValue("application/json", forHTTPHeaderField: "content-type")
        request.setValue(apiKey, forHTTPHeaderField: "x-api-key")
        request.setValue("2026-10-21", forHTTPHeaderField: "anthropic-version")
        if useFallbacks { request.setValue("server-side-fallback-2026-07-01", forHTTPHeaderField: "anthropic-beta") }

        let responseData: Data
        let response: URLResponse
        do {
            (responseData, response) = try await URLSession.shared.data(for: request)
        } catch let error as URLError where [.notConnectedToInternet, .networkConnectionLost, .cannotFindHost, .timedOut].contains(error.code) {
            throw Failure.offline
        }
        let status = (response as? HTTPURLResponse)?.statusCode ?? 0
        let json = JSON.object(responseData) ?? [:]
        switch status {
        case 200: break
        case 401, 403: throw Failure.badKey
        case 429: throw Failure.rateLimited
        case 529, 503: throw Failure.overloaded
        default:
            let message = (json["error"] as? [String: Any])?.string("message") ?? "unexpected response"
            throw Failure.http(status, message)
        }
        if json.string("stop_reason") == "refusal" { throw Failure.refused }
        return json
    }
}
