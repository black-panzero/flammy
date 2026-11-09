import Foundation
import Observation

enum TransportKind: String, CaseIterable, Identifiable, Sendable {
    case bluetooth, simulated, studioSim
    var id: String { rawValue }
    var title: String {
        switch self {
        case .bluetooth: "Bluetooth"
        case .simulated: "Simulated"
        case .studioSim: "Studio sim"
        }
    }
}

enum SpeedPreset: String, CaseIterable, Identifiable, Sendable {
    case gentle, normal, lively
    var id: String { rawValue }
    var title: String { rawValue.capitalized }
    /// Joystick full-deflection limits (m/s, rad/s).
    var maxV: Double { switch self { case .gentle: 0.15; case .normal: 0.30; case .lively: 0.55 } }
    var maxW: Double { switch self { case .gentle: 1.2; case .normal: 2.0; case .lively: 3.0 } }
}

/// How the iPhone sits on Flamy. The default physical mount (robots/flamy/urdf, `screen_forward:=true`)
/// puts the face forward, so the rear camera looks backward along the robot's −x axis.
enum MountOrientation: String, CaseIterable, Identifiable, Sendable {
    /// Face looks where Flamy drives; the rear camera looks behind. Vision-guided skills drive
    /// camera-first (in reverse), which a balancer does equally well.
    case screenForward
    /// Rear camera looks where Flamy drives; the face looks behind.
    case cameraForward
    var id: String { rawValue }
    var title: String { self == .screenForward ? "Face forward" : "Camera forward" }
    var explanation: String {
        switch self {
        case .screenForward:
            "The face leads. Flamy reverses, camera first, when it needs to see where it's going, and uses the front camera to find you."
        case .cameraForward:
            "The camera leads and the face looks back toward you."
        }
    }
    /// +1 when the rear camera looks along robot +x, −1 when it looks along −x.
    var cameraSign: Double { self == .cameraForward ? 1 : -1 }
}

/// User preferences, persisted in UserDefaults. Secrets live in the Keychain, never here.
@MainActor
@Observable
final class Settings {
    @ObservationIgnored private let defaults: UserDefaults

    var transport: TransportKind { didSet { defaults.set(transport.rawValue, forKey: "transport") } }
    var studioHost: String { didSet { defaults.set(studioHost, forKey: "studioHost") } }
    var studioEnabled: Bool { didSet { defaults.set(studioEnabled, forKey: "studioEnabled") } }
    var speedPreset: SpeedPreset { didSet { defaults.set(speedPreset.rawValue, forKey: "speedPreset") } }
    var mountOrientation: MountOrientation {
        didSet { defaults.set(mountOrientation.rawValue, forKey: "mountOrientation") }
    }
    var perceptionEnabled: Bool { didSet { defaults.set(perceptionEnabled, forKey: "perceptionEnabled") } }
    var wakePhraseEnabled: Bool { didSet { defaults.set(wakePhraseEnabled, forKey: "wakePhraseEnabled") } }
    var claudeModel: String { didSet { defaults.set(claudeModel, forKey: "claudeModel") } }
    var claudeFallbacks: Bool { didSet { defaults.set(claudeFallbacks, forKey: "claudeFallbacks") } }
    var hasOnboarded: Bool { didSet { defaults.set(hasOnboarded, forKey: "hasOnboarded") } }
    var lastPeripheralID: UUID? {
        didSet { defaults.set(lastPeripheralID?.uuidString, forKey: "lastPeripheralID") }
    }

    static let defaultClaudeModel = "claude-opus-5-5"

    init(defaults: UserDefaults = .standard) {
        self.defaults = defaults
        transport = TransportKind(rawValue: defaults.string(forKey: "transport") ?? "") ?? .simulated
        studioHost = defaults.string(forKey: "studioHost") ?? ""
        studioEnabled = defaults.bool(forKey: "studioEnabled")
        speedPreset = SpeedPreset(rawValue: defaults.string(forKey: "speedPreset") ?? "") ?? .gentle
        mountOrientation = MountOrientation(rawValue: defaults.string(forKey: "mountOrientation") ?? "") ?? .screenForward
        perceptionEnabled = defaults.object(forKey: "perceptionEnabled") as? Bool ?? true
        wakePhraseEnabled = defaults.bool(forKey: "wakePhraseEnabled")
        claudeModel = defaults.string(forKey: "claudeModel") ?? Self.defaultClaudeModel
        claudeFallbacks = defaults.object(forKey: "claudeFallbacks") as? Bool ?? true
        hasOnboarded = defaults.bool(forKey: "hasOnboarded")
        lastPeripheralID = defaults.string(forKey: "lastPeripheralID").flatMap(UUID.init(uuidString:))
    }
}
