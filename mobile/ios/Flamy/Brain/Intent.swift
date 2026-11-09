import Foundation

enum Emote: String, CaseIterable, Sendable, Codable {
    case neutral, happy, curious, focused, surprised, sleepy, sad, love, dizzy, listening, thinking

    var spoken: String {
        switch self {
        case .neutral: "calm"
        case .dizzy: "dizzy"
        case .love: "loved"
        default: rawValue
        }
    }
}

/// Something Flamy can do. The on-device parser and the Claude planner both produce these.
enum Intent: Equatable, Sendable {
    case stop
    case comeHere
    case followMe
    case lookAtMe
    case turnAround
    case goTo(place: String)
    case check(place: String, question: String?)
    case dance
    case emote(Emote)
    case savePlace(name: String)
    case arm(Bool)
    case say(String)
    case battery

    /// Whether this intent moves the wheels (and so needs an armed robot).
    var moves: Bool {
        switch self {
        case .comeHere, .followMe, .lookAtMe, .turnAround, .goTo, .check, .dance: true
        default: false
        }
    }

    var isSavePlace: Bool { if case .savePlace = self { true } else { false } }

    var title: String {
        switch self {
        case .stop: "Stop"
        case .comeHere: "Coming to you"
        case .followMe: "Following you"
        case .lookAtMe: "Looking at you"
        case .turnAround: "Turning around"
        case .goTo(let place): "Going to \(place)"
        case .check(let place, _): "Checking \(place)"
        case .dance: "Dancing"
        case .emote(let e): "Feeling \(e.spoken)"
        case .savePlace(let name): "Remembering \(name)"
        case .arm(let on): on ? "Standing up" : "Resting"
        case .say: "Speaking"
        case .battery: "Battery"
        }
    }
}

/// The default visual question for `check <place>` (from the product brief).
enum CheckQuestion {
    static let door = "Is the door open, closed or ajar? Answer JSON {verdict, confidence, reason}"

    static func question(for place: String, custom: String?) -> String {
        if let custom, !custom.isEmpty { return custom }
        return place.lowercased().contains("door") ? door
            : "Look at the \(place). Is anything unusual, open, left on, or out of place? Answer JSON {verdict, confidence, reason}"
    }
}
