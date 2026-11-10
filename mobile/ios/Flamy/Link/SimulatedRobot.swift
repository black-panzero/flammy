import Foundation

/// A toy Flamy that speaks real FWP1 bytes, so the app is fully usable without hardware
/// and the whole encode → transport → decode path is exercised.
///
/// Not physics: a rate-limited speed ramp, lean proportional to acceleration, odometry
/// integration, a slowly draining battery, ownership and TTL rules as in PROTOCOL.md.
@MainActor
final class SimulatedRobot {
    var emit: (@MainActor ([UInt8]) -> Void)?

    private var params: [UInt8: Float] = Dictionary(uniqueKeysWithValues: ParamSpec.all.map { ($0.id, $0.defaultValue) })
    private var status: FWP1.RobotStatus = .idle
    private var armed = false
    private var owner: UInt8 = 0
    private var faults = FWP1.Faults()
    private var targetV = 0.0, targetW = 0.0
    private var v = 0.0, w = 0.0
    private var x = 0.0, y = 0.0, heading = 0.0
    private var pitch = 0.0, pitchRate = 0.0
    private var vbat = 12.35
    private var driveDeadline: ContinuousClock.Instant?
    private var lastOwnerFrame = ContinuousClock.now
    private var stateChange = ContinuousClock.now
    private let boot = ContinuousClock.now
    private var seq: UInt8 = 0
    private var loop: Task<Void, Never>?
    private var phase = 0.0

    func start() {
        guard loop == nil else { return }
        loop = Task { [weak self] in
            let period = Duration.milliseconds(33)   // ~30 Hz telemetry keeps the main actor calm
            var next = ContinuousClock.now
            while !Task.isCancelled {
                next += period
                self?.step(dt: period.seconds)
                try? await Task.sleep(until: next, clock: .continuous)
            }
        }
    }

    func stop() {
        loop?.cancel()
        loop = nil
    }

    func receive(_ bytes: [UInt8]) {
        guard let frame = try? FWP1.decode(bytes), let message = try? FWP1.Message(frame: frame) else { return }
        let src = frame.src
        if src == owner { lastOwnerFrame = .now }
        switch message {
        case .hello:
            reply(.info(FWP1.Info(proto: 1, board: 255, motor: 0, caps: 0x01 | 0x10,
                                  firmware: "sim-0.1.0", name: "Flamy-SIM1")))
            for spec in ParamSpec.all { reply(.param(id: spec.id, value: params[spec.id] ?? spec.defaultValue)) }
        case .heartbeat:
            break
        case .drive(let vMm, let wMrad, let ttl):
            guard src == owner else { return reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 3)) }
            targetV = Double(vMm) / 1000
            targetW = Double(wMrad) / 1000
            driveDeadline = .now + .milliseconds(Int(ttl))
            faults.remove(.commandTimeout)
        case .drive3(let vxMm, _, let wMrad, let ttl):   // Flamy can't strafe: vx → v, vy ignored
            guard src == owner else { return reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 3)) }
            targetV = Double(vxMm) / 1000
            targetW = Double(wMrad) / 1000
            driveDeadline = .now + .milliseconds(Int(ttl))
            faults.remove(.commandTimeout)
        case .estop:
            setStatus(.estop)
            armed = false
            targetV = 0; targetW = 0; v = 0; w = 0
        case .arm(let on):
            if owner == 0 { owner = src; lastOwnerFrame = .now }
            armed = on
            if on { faults.remove(.commandTimeout); setStatus(.armedWait) } else { setStatus(.idle) }
            reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 0))
        case .mode(let m):
            if m == FWP1.Mode.calibrateIMU.rawValue { setStatus(.calibrating) }
            if m == FWP1.Mode.idle.rawValue { armed = false; setStatus(.idle) }
            reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 0))
        case .claim:
            owner = src
            lastOwnerFrame = .now
            reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 0))
        case .paramSet(let id, let value):
            guard let spec = ParamSpec.byID[id] else {
                return reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 2))
            }
            params[id] = spec.clamp(value)
            reply(.param(id: id, value: spec.clamp(value)))
        case .paramGet(let id):
            if id == 0xFF {
                for spec in ParamSpec.all { reply(.param(id: spec.id, value: params[spec.id] ?? spec.defaultValue)) }
            } else if let value = params[id] {
                reply(.param(id: id, value: value))
            }
        case .paramSave:
            reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 0))
        case .wifiSet(let ssid, _):
            reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 0))
            reply(.log(level: 1, text: "Saved Wi-Fi \(String(decoding: ssid, as: UTF8.self)) (simulated)"))
        case .stand, .skill:   // the simulated robot has no kickstand: refuse like a robot without one
            reply(.ack(ackedType: frame.type, ackedSeq: frame.seq, status: 1))
        case .emoteLED, .state, .param, .info, .log, .ack, .joints, .imu, .actuators:
            break
        }
    }

    // MARK: Model

    private func step(dt: Double) {
        let now = ContinuousClock.now
        phase += dt

        if let deadline = driveDeadline, now > deadline { targetV = 0; targetW = 0; driveDeadline = nil }
        let timeout = param(13) / 1000
        if armed, owner != 0, (now - lastOwnerFrame).seconds > timeout {
            faults.insert(.commandTimeout)
            targetV = 0; targetW = 0
        }

        switch status {
        case .armedWait where (now - stateChange) > .milliseconds(600): setStatus(.balancing)
        case .calibrating where (now - stateChange) > .seconds(2): setStatus(armed ? .balancing : .idle)
        default: break
        }

        let moving = status == .balancing || status == .wheelsTest
        let maxV = param(11) / 1000
        let maxA = param(12) / 1000
        let goalV = moving ? targetV.clamped(to: -maxV...maxV) : 0
        let goalW = moving ? targetW : 0
        let previousV = v
        v += (goalV - v).clamped(to: -maxA * dt...maxA * dt)
        w += (goalW - w) * min(1, dt / 0.15)
        let accel = (v - previousV) / dt

        heading = AngleMath.wrap(heading + w * dt)
        x += v * cos(heading) * dt
        y += v * sin(heading) * dt

        let trim = param(8)
        let wobble = status == .balancing ? 0.35 * sin(phase * 5.3) + 0.15 * sin(phase * 11.1) : 0
        let lean = status == .balancing ? accel * 2.2 + v * 3 : (status == .estop ? 12 : 0)
        let newPitch = trim + lean + wobble
        pitchRate = (newPitch - pitch) / dt
        pitch += (newPitch - pitch) * 0.5

        vbat = max(9.6, vbat - dt * (0.00004 + abs(v) * 0.0002))
        if vbat < param(19) / 1000 { faults.insert(.lowBattery) }

        var s = FWP1.State()
        s.tMs = UInt32(truncatingIfNeeded: Int((now - boot).seconds * 1000))
        s.pitchDeg = pitch
        s.pitchRateDps = pitchRate
        s.yawRateDps = w * 180 / .pi
        let half = w * param(16) / 2
        s.vLeft = v * 1000 - half
        s.vRight = v * 1000 + half
        s.xMm = x * 1000
        s.yMm = y * 1000
        s.headingDeg = heading * 180 / .pi
        s.vbatMv = Int(vbat * 1000)
        s.state = status.rawValue
        s.faults = faults.rawValue
        s.owner = owner
        s.cmdV = v * 1000
        s.cmdW = w * 1000
        s.loopUs = 5000 + Int.random(in: -8...8)
        reply(.state(s))
    }

    /// Current value, falling back to the ParamTable default (single source of truth).
    private func param(_ id: UInt8) -> Double {
        Double(params[id] ?? ParamSpec.byID[id]?.defaultValue ?? 0)
    }

    private func setStatus(_ new: FWP1.RobotStatus) {
        status = new
        stateChange = .now
    }

    private func reply(_ message: FWP1.Message) {
        seq &+= 1
        guard let bytes = try? message.frame(seq: seq, src: .simRobot) else { return }
        emit?(bytes)
    }
}

/// Transport adapter for the in-app simulator.
@MainActor
final class SimTransport: RobotTransport {
    let kind = TransportKind.simulated
    var onFrame: (@MainActor ([UInt8]) -> Void)?
    var onStatus: (@MainActor (LinkStatus) -> Void)?
    private let robot = SimulatedRobot()

    func start() {
        robot.emit = { [weak self] bytes in self?.onFrame?(bytes) }
        robot.start()
        onStatus?(.connected("Flamy-SIM1"))
    }

    func stop() {
        robot.stop()
        robot.emit = nil
        onStatus?(.idle)
    }

    func send(_ frame: [UInt8], urgent: Bool) {
        robot.receive(frame)
    }
}
