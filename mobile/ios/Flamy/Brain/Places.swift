import Foundation
import Observation
import UIKit

struct Place: Identifiable, Codable, Equatable, Sendable {
    var id: UUID
    var name: String
    var pose: Pose2D
    var frame: Localization.Frame
    var hasAnchor: Bool
    var createdAt: Date
    var thumbnailFile: String?
}

/// Named spots ("Front door"). Saved as an ARAnchor plus a persisted ARWorldMap when ARKit is
/// tracking, else as a wheel-odometry pose. Stored in Application Support as JSON + JPEGs.
@MainActor
@Observable
final class Places {
    private(set) var places: [Place] = []
    private(set) var isSaving = false

    @ObservationIgnored private let directory: URL
    @ObservationIgnored private var thumbnails: [UUID: UIImage] = [:]

    init() {
        let base = FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask).first
            ?? URL(fileURLWithPath: NSTemporaryDirectory())
        directory = base.appendingPathComponent("Places", isDirectory: true)
        try? FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        load()
    }

    var worldMapURL: URL { directory.appendingPathComponent("world.arexperience") }
    var savedWorldMap: Data? { try? Data(contentsOf: worldMapURL) }

    // MARK: Mutations

    @discardableResult
    func save(name: String, localization: Localization, perception: Perception) async -> Place? {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty else { return nil }
        isSaving = true
        defer { isSaving = false }

        let frame = localization.preferredFrame
        guard let pose = localization.pose(in: frame) else { return nil }
        let id = UUID()
        let anchored = frame == .vio && perception.addPlaceAnchor(id: id)
        var place = Place(id: id, name: trimmed, pose: pose, frame: frame, hasAnchor: anchored,
                          createdAt: .now, thumbnailFile: nil)

        if let jpeg = await perception.capturePhoto(), let image = UIImage(data: jpeg) {
            let thumb = image.preparingThumbnail(of: CGSize(width: 360, height: 360 * image.size.height / max(1, image.size.width))) ?? image
            if let data = thumb.jpegData(compressionQuality: 0.7) {
                let file = "\(id.uuidString).jpg"
                try? data.write(to: directory.appendingPathComponent(file), options: .atomic)
                place.thumbnailFile = file
                thumbnails[id] = thumb
            }
        }
        // Replace a place with the same name ("Front door" saved again).
        if let existing = places.first(where: { $0.name.caseInsensitiveCompare(trimmed) == .orderedSame }) {
            delete(existing, perception: perception)
        }
        places.insert(place, at: 0)
        persist()
        if anchored, let map = await perception.saveWorldMap() {
            try? map.write(to: worldMapURL, options: .atomic)
        }
        return place
    }

    func delete(_ place: Place, perception: Perception) {
        places.removeAll { $0.id == place.id }
        if place.hasAnchor { perception.removePlaceAnchor(id: place.id) }
        if let file = place.thumbnailFile { try? FileManager.default.removeItem(at: directory.appendingPathComponent(file)) }
        thumbnails[place.id] = nil
        persist()
    }

    func rename(_ place: Place, to name: String) {
        guard let i = places.firstIndex(where: { $0.id == place.id }) else { return }
        places[i].name = name
        persist()
    }

    /// Relocalisation moves anchors; keep place poses in sync.
    func apply(_ updates: [AnchorUpdate]) {
        var changed = false
        for update in updates {
            guard let i = places.firstIndex(where: { $0.id == update.id }) else { continue }
            if places[i].pose.distance(to: update.pose) > 0.02 {
                places[i].pose.x = update.pose.x
                places[i].pose.y = update.pose.y
                changed = true
            }
        }
        if changed { persist() }
    }

    /// Studio `place` messages.
    func addFromStudio(name: String, pose: Pose2D) {
        places.insert(Place(id: UUID(), name: name, pose: pose, frame: .odometry, hasAnchor: false,
                            createdAt: .now, thumbnailFile: nil), at: 0)
        persist()
    }

    // MARK: Lookup

    func thumbnail(for place: Place) -> UIImage? {
        if let cached = thumbnails[place.id] { return cached }
        guard let file = place.thumbnailFile,
              let image = UIImage(contentsOfFile: directory.appendingPathComponent(file).path) else { return nil }
        thumbnails[place.id] = image
        return image
    }

    func thumbnailJPEG(for place: Place) -> Data? {
        place.thumbnailFile.flatMap { try? Data(contentsOf: directory.appendingPathComponent($0)) }
    }

    /// Forgiving match: "the front door", "front door", "frontdoor", one typo.
    func find(_ query: String) -> Place? {
        let q = Self.normalize(query)
        guard !q.isEmpty else { return nil }
        if let exact = places.first(where: { Self.normalize($0.name) == q }) { return exact }
        if let contained = places.first(where: { Self.normalize($0.name).contains(q) || q.contains(Self.normalize($0.name)) }) {
            return contained
        }
        return places.min { Self.distance(Self.normalize($0.name), q) < Self.distance(Self.normalize($1.name), q) }
            .flatMap { Self.distance(Self.normalize($0.name), q) <= max(1, q.count / 5) ? $0 : nil }
    }

    static func normalize(_ s: String) -> String {
        var t = s.lowercased()
        for article in ["the ", "my ", "our ", "a "] where t.hasPrefix(article) { t.removeFirst(article.count) }
        return t.filter { $0.isLetter || $0.isNumber }
    }

    private static func distance(_ a: String, _ b: String) -> Int {
        let a = Array(a), b = Array(b)
        guard !a.isEmpty else { return b.count }
        guard !b.isEmpty else { return a.count }
        var row = Array(0...b.count)
        for i in 1...a.count {
            var previous = row[0]
            row[0] = i
            for j in 1...b.count {
                let current = row[j]
                row[j] = a[i - 1] == b[j - 1] ? previous : min(previous, row[j], row[j - 1]) + 1
                previous = current
            }
        }
        return row[b.count]
    }

    func studioPayload() -> [String: Any] {
        ["type": "places", "places": places.map { ["id": $0.id.uuidString, "name": $0.name, "x": $0.pose.x, "y": $0.pose.y, "yaw": $0.pose.yaw] }]
    }

    // MARK: Persistence

    private var indexURL: URL { directory.appendingPathComponent("places.json") }

    private func load() {
        guard let data = try? Data(contentsOf: indexURL),
              let decoded = try? JSONDecoder().decode([Place].self, from: data) else { return }
        places = decoded
    }

    private func persist() {
        if let data = try? JSONEncoder().encode(places) { try? data.write(to: indexURL, options: .atomic) }
    }
}
