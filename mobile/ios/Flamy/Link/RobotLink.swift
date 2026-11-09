import Foundation
import Observation
import UIKit

/// The phone's side of FWP1: owns the active transport, the 20 Hz command loop, 5 Hz
/// heartbeat, sequence numbers, and decoding into `RobotState`.
///
/// Safety rules it implements (the firmware enforces them too):
/// - DRIVE goes out at 20 Hz only while there is intent, each with a 300 ms TTL, so a dropped
///   link or a frozen app stops the robot within 300 ms.
/// - ESTOP is sent immediately (bypassing flow control) and repeated twice in the next 100 ms.
@MainActor
@Observable
final class RobotLink {
    let state: RobotState

    private(set) var status: LinkStatus = .idle
    private(set) var transportKind: TransportKind = .simulated
    private(set) var info: FWP1.Info?
    private(set) var params: [UInt8: Float] = [:]
    private(set) var rssi: Int?
    private(set) var discovered: [DiscoveredRobot] = []
    private(set) var logs: [String] = []
    private(set) var lastAck: (type: UInt8, status: UInt8)?
    /// Last DRIVE actually sent (m/s, rad/s) — what the robot is being asked to do.
    private(set) var sentCommand: DriveCommand = .zero

    /// Called at 20 Hz to ask the arbiter what to drive. `nil` = no intent.
    @ObservationIgnored var commandProvider: (@MainActor () -> DriveCommand?)?
    @ObservationIgnored var onEstop: (@MainActor () -> Void)?
    @ObservationIgnored var onPaired: (@MainActor (UUID) -> Void)?
    /// Every decoded robot message (Studio relay, logs).
    @ObservationIgnored var onMessage: (@MainActor (FWP1.Message) -> Void)?

    @ObservationIgnored private var transport: RobotTransport?
    @ObservationIgnored private var seq: UInt8 = 0
    @ObservationIgnored private var loop: Task<Void, Never>?
    @ObservationIgnored private var lastDriveWasZero = true
    @ObservationIgnored private var tick = 0
    @ObservationIgnored private let started = ContinuousClock.now

    static let commandTTLms = 300

    init(state: RobotState) {
        self.state = state
    }

    var isConnected: Bool { status.isConnected }
    var robotName: String { info?.name ?? (isConnected ? status.label : "Flamy") }

    // MARK: Lifecycle

    func use(_ kind: TransportKind, studioHost: String, preferredPeripheral: UUID?) {
        disconnect()
        transportKind = kind
        let t: RobotTransport
        switch kind {
        case .simulated:
            t = SimTransport()
        case .studioSim:
            t = UDPTransport(host: studioHost, port: 4211)
        case .bluetooth:
            let ble = BLETransport(preferredID: preferredPeripheral)
            ble.onDiscovered = { [weak self] in self?.discovered = $0 }
            ble.onRSSI = { [weak self] in self?.rssi = $0 }
            ble.onPaired = { [weak self] id, _ in self?.onPaired?(id) }
            t = ble
        }
        t.onFrame = { [weak self] in self?.handle(bytes: $0) }
        t.onStatus = { [weak self] in self?.handle(status: $0) }
        transport = t
        t.start()
        startLoop()
    }

    func disconnect() {
        loop?.cancel()
        loop = nil
        transport?.stop()
        transport = nil
        status = .idle
        info = nil
        rssi = nil
        state.reset()
    }

    /// Pairing: BLE scan without auto-connect.
    func scanForRobots() {
        if transportKind != .bluetooth || transport == nil {
            use(.bluetooth, studioHost: "", preferredPeripheral: nil)
        }
        (transport as? BLETransport)?.scanForPairing()
    }

    func pair(with id: UUID) {
        (transport as? BLETransport)?.pair(with: id)
    }

    // MARK: Commands

    func estop() {
        sendMessage(.estop, urgent: true)
        onEstop?()
        // Repeat: a single lost BLE write must not decide whether the robot stops.
        Task { [weak self] in
            for _ in 0..<2 {
                try? await Task.sleep(for: .milliseconds(50))
                self?.sendMessage(.estop, urgent: true)
            }
        }
    }

    func arm(_ on: Bool) {
        if on {
            sendMessage(.claim(force: false))
            sendMessage(.mode(FWP1.Mode.balance.rawValue))
        }
        sendMessage(.arm(on))
    }

    func setMode(_ mode: FWP1.Mode) { sendMessage(.mode(mode.rawValue)) }
    func claim() { sendMessage(.claim(force: false)) }

    func setParam(_ id: UInt8, _ value: Float) {
        let clamped = ParamSpec.byID[id]?.clamp(value) ?? value
        params[id] = clamped            // optimistic; the robot replies with the applied value
        sendMessage(.paramSet(id: id, value: clamped))
    }

    func requestParams() { sendMessage(.paramGet(id: 0xFF)) }
    func saveParams() { sendMessage(.paramSave) }
    func sendWiFi(ssid: String, password: String) { sendMessage(.wifi(ssid: ssid, password: password)) }
    func emoteLED(r: UInt8, g: UInt8, b: UInt8, pattern: UInt8) {
        sendMessage(.emoteLED(r: r, g: g, b: b, pattern: pattern))
    }

    @discardableResult
    func sendMessage(_ message: FWP1.Message, urgent: Bool = false) -> Bool {
        guard let transport else { return false }
        seq &+= 1
        do {
            transport.send(try message.frame(seq: seq, src: .phone), urgent: urgent)
            return true
        } catch {
            Log.link.error("encode failed: \(String(describing: error), privacy: .public)")
            return false
        }
    }

    // MARK: Loop

    private func startLoop() {
        loop?.cancel()
        loop = Task { [weak self] in
            var next = ContinuousClock.now
            while !Task.isCancelled {
                next += .milliseconds(50)
                self?.loopTick()
                try? await Task.sleep(until: next, clock: .continuous)
            }
        }
    }

    private func loopTick() {
        tick += 1
        // 5 Hz heartbeat, always: it also keeps UDP telemetry subscribed before we are "connected".
        if tick % 4 == 0 {
            let ms = UInt32(truncatingIfNeeded: Int((ContinuousClock.now - started).seconds * 1000))
            sendMessage(.heartbeat(tMs: ms))
        }
        // HELLO until the robot has introduced itself.
        if info == nil, tick % 40 == 1 {
            sendMessage(.hello(role: FWP1.Role.phone.rawValue, name: String(UIDevice.current.name.prefix(16))))
        }
        guard isConnected else { return }

        let intent = commandProvider?()
        if let intent, !intent.isZero {
            send(drive: intent)
            lastDriveWasZero = false
        } else if !lastDriveWasZero {
            send(drive: .zero)          // one explicit stop instead of waiting for TTL expiry
            lastDriveWasZero = true
        }
    }

    private func send(drive command: DriveCommand) {
        if !state.phoneOwnsRobot, tick % 10 == 0 { claim() }
        sentCommand = command
        sendMessage(.driveCommand(vMmS: command.v * 1000, wMradS: command.w * 1000, ttlMs: Self.commandTTLms))
    }

    // MARK: Inbound

    private func handle(status new: LinkStatus) {
        let wasConnected = status.isConnected
        status = new
        if new.isConnected, !wasConnected {
            info = nil
            sendMessage(.hello(role: FWP1.Role.phone.rawValue, name: String(UIDevice.current.name.prefix(16))))
            claim()
        }
        if !new.isConnected { rssi = nil }
    }

    private func handle(bytes: [UInt8]) {
        guard let frame = try? FWP1.decode(bytes) else { return }
        guard let message = try? FWP1.Message(frame: frame) else { return }
        switch message {
        case .state(let s): state.apply(s)
        case .param(let id, let value): params[id] = value
        case .info(let i): info = i
        case .log(let level, let text):
            appendLog("[\(["debug", "info", "warn", "error"][Int(min(level, 3))])] \(text)")
        case .ack(let type, _, let st):
            lastAck = (type, st)
            if st != 0 { appendLog("Robot refused \(FWP1.MessageType(rawValue: type)?.wireName ?? "\(type)") (\(st))") }
        default: break
        }
        onMessage?(message)
    }

    private func appendLog(_ line: String) {
        logs.append(line)
        if logs.count > 200 { logs.removeFirst(logs.count - 200) }
    }
}
