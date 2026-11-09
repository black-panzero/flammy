import Foundation

enum LinkStatus: Equatable, Sendable {
    case idle
    case unavailable(String)      // Bluetooth off / unauthorised / no host set
    case scanning
    case connecting(String)
    case connected(String)
    case reconnecting(String)

    var isConnected: Bool { if case .connected = self { true } else { false } }

    var label: String {
        switch self {
        case .idle: "Not connected"
        case .unavailable(let why): why
        case .scanning: "Looking for Flamy…"
        case .connecting(let name): "Connecting to \(name)…"
        case .connected(let name): name
        case .reconnecting(let name): "Reconnecting to \(name)…"
        }
    }
}

struct DiscoveredRobot: Identifiable, Equatable, Sendable {
    let id: UUID
    var name: String
    var rssi: Int
    var lastSeen: Date
}

/// One link to a robot: BLE, the in-app simulator, or UDP to the Studio sim robot.
/// Every transport delivers whole FWP1 frames (one per notification / datagram) on the main actor.
@MainActor
protocol RobotTransport: AnyObject {
    var kind: TransportKind { get }
    var onFrame: (@MainActor ([UInt8]) -> Void)? { get set }
    var onStatus: (@MainActor (LinkStatus) -> Void)? { get set }
    func start()
    func stop()
    /// `urgent` frames (ESTOP) bypass flow control.
    func send(_ frame: [UInt8], urgent: Bool)
}
