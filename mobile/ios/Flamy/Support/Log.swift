import Foundation
import os

enum Log {
    static let link = Logger(subsystem: "ai.perceptx.flamy", category: "link")
    static let brain = Logger(subsystem: "ai.perceptx.flamy", category: "brain")
    static let perception = Logger(subsystem: "ai.perceptx.flamy", category: "perception")
    static let voice = Logger(subsystem: "ai.perceptx.flamy", category: "voice")
    static let studio = Logger(subsystem: "ai.perceptx.flamy", category: "studio")
}

/// JSON helpers for the Studio WebSocket and the Claude API (Foundation only, no Codable ceremony
/// for open-ended dictionaries).
enum JSON {
    static func data(_ object: Any) -> Data? {
        guard JSONSerialization.isValidJSONObject(object) else { return nil }
        return try? JSONSerialization.data(withJSONObject: object, options: [])
    }

    static func string(_ object: Any) -> String? {
        data(object).flatMap { String(data: $0, encoding: .utf8) }
    }

    static func object(_ data: Data) -> [String: Any]? {
        (try? JSONSerialization.jsonObject(with: data)) as? [String: Any]
    }
}

extension Dictionary where Key == String, Value == Any {
    func double(_ key: String) -> Double? {
        if let d = self[key] as? Double { return d }
        if let n = self[key] as? NSNumber { return n.doubleValue }
        return nil
    }
    func string(_ key: String) -> String? { self[key] as? String }
    func bool(_ key: String) -> Bool? { (self[key] as? NSNumber)?.boolValue ?? (self[key] as? Bool) }
}
