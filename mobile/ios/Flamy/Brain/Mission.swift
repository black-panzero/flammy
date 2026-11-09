import Foundation

struct MissionStep: Identifiable, Equatable, Sendable {
    enum Status: String, Sendable { case pending, running, done, failed, skipped }
    let id = UUID()
    var label: String
    var status: Status = .pending
}

struct MissionReport: Equatable, Sendable {
    var text: String
    var verdict: String?
    var confidence: Double?
    var photo: Data?
}

struct Mission: Identifiable, Equatable, Sendable {
    enum Status: String, Sendable { case queued, running, done, failed, aborted }

    let id = UUID()
    var title: String
    var status: Status = .queued
    var steps: [MissionStep] = []
    var report: MissionReport?
    let startedAt = Date()
    /// Missions that move or inspect get a card in Talk; quick ones (an emote) don't.
    var showsCard: Bool

    var isActive: Bool { status == .queued || status == .running }

    func studioPayload() -> [String: Any] {
        var report: [String: Any]? = nil
        if let r = self.report {
            var dict: [String: Any] = ["text": r.text]
            if let v = r.verdict { dict["verdict"] = v }
            if let c = r.confidence { dict["confidence"] = c }
            if let p = r.photo { dict["image_b64"] = p.base64EncodedString() }
            report = dict
        }
        var payload: [String: Any] = [
            "type": "mission", "id": id.uuidString, "title": title, "status": status.rawValue,
            "steps": steps.map { ["label": $0.label, "status": $0.status.rawValue] },
        ]
        if let report { payload["report"] = report }
        return payload
    }
}

enum MissionError: LocalizedError, Equatable {
    case cancelled
    case safety(String)
    case timeout
    case notArmed
    case linkLost
    case failed(String)

    var errorDescription: String? {
        switch self {
        case .cancelled: "Stopped"
        case .safety(let why): why
        case .timeout: "That took too long, so I stopped"
        case .notArmed: "I'm sitting down. Arm me in Drive first"
        case .linkLost: "I lost my connection to my body"
        case .failed(let why): why
        }
    }
}
