import Foundation
import Network

/// FWP1 over UDP to the Studio sim robot (or a Wi-Fi robot). One frame per datagram.
///
/// 127.0.0.1 means the phone itself, so this targets the laptop's LAN address, port 4211 for the
/// sim robot (4210 for a real robot on Wi-Fi). The robot replies to our source port.
@MainActor
final class UDPTransport: RobotTransport {
    let kind = TransportKind.studioSim
    var onFrame: (@MainActor ([UInt8]) -> Void)?
    var onStatus: (@MainActor (LinkStatus) -> Void)?

    private let host: String
    private let port: UInt16
    private var connection: NWConnection?
    private let queue = DispatchQueue(label: "ai.perceptx.flamy.udp")
    private var lastRx: ContinuousClock.Instant?
    private var watchdog: Task<Void, Never>?

    init(host: String, port: UInt16 = 4211) {
        self.host = host.trimmingCharacters(in: .whitespaces)
        self.port = port
    }

    var label: String { "\(host):\(port)" }

    func start() {
        guard !host.isEmpty, let nwPort = NWEndpoint.Port(rawValue: port) else {
            onStatus?(.unavailable("Set the laptop's IP address"))
            return
        }
        stopConnection()
        let connection = NWConnection(host: NWEndpoint.Host(host), port: nwPort, using: .udp)
        self.connection = connection
        Self.observeState(of: connection, ref: WeakRef(self))
        connection.start(queue: queue)
        onStatus?(.connecting(label))
        receive(on: connection)
        startWatchdog()
    }

    func stop() {
        stopConnection()
        onStatus?(.idle)
    }

    func send(_ frame: [UInt8], urgent: Bool) {
        guard let connection else { return }
        Self.send(Data(frame), on: connection)
    }

    private func stopConnection() {
        watchdog?.cancel()
        watchdog = nil
        connection?.stateUpdateHandler = nil
        connection?.cancel()
        connection = nil
        lastRx = nil
    }

    private func handleState(_ description: String) {
        if description.hasPrefix("failed") {
            onStatus?(.reconnecting(label))
            // Rebuild the connection after a short pause.
            Task { [weak self] in
                try? await Task.sleep(for: .seconds(2))
                self?.start()
            }
        } else if description.hasPrefix("waiting") {
            onStatus?(.reconnecting(label))
        }
    }

    private func receive(on connection: NWConnection) {
        Self.receiveOne(on: connection, ref: WeakRef(self))
    }

    fileprivate func didReceive(_ bytes: [UInt8]?, failed: Bool, from connection: NWConnection) {
        guard self.connection === connection else { return }
        if let bytes, !bytes.isEmpty {
            if lastRx == nil { onStatus?(.connected(label)) }
            lastRx = .now
            onFrame?(bytes)
        }
        if !failed { receive(on: connection) }
    }

    // Network callbacks run on `queue`; they are built outside the main actor so they never
    // inherit main-actor isolation, and they hand Sendable values back.

    private nonisolated static func observeState(of connection: NWConnection, ref: WeakRef<UDPTransport>) {
        connection.stateUpdateHandler = { state in
            let description: String? = switch state {
            case .ready: "ready"
            case .failed(let error): "failed: \(error.localizedDescription)"
            case .waiting(let error): "waiting: \(error.localizedDescription)"
            default: nil
            }
            guard let description else { return }
            Task { @MainActor in ref.object?.handleState(description) }
        }
    }

    private nonisolated static func send(_ data: Data, on connection: NWConnection) {
        connection.send(content: data, completion: .contentProcessed { error in
            if let error { Log.link.debug("UDP send: \(error.localizedDescription, privacy: .public)") }
        })
    }

    private nonisolated static func receiveOne(on connection: NWConnection, ref: WeakRef<UDPTransport>) {
        connection.receiveMessage { content, _, _, error in
            let bytes = content.map { [UInt8]($0) }
            let failed = error != nil
            Task { @MainActor in ref.object?.didReceive(bytes, failed: failed, from: connection) }
        }
    }

    /// UDP has no connection state: "connected" means telemetry arrived recently.
    private func startWatchdog() {
        watchdog = Task { [weak self] in
            while !Task.isCancelled {
                try? await Task.sleep(for: .seconds(1))
                guard let self, let last = self.lastRx else { continue }
                if ContinuousClock.now - last > .seconds(2) {
                    self.lastRx = nil
                    self.onStatus?(.reconnecting(self.label))
                }
            }
        }
    }
}
