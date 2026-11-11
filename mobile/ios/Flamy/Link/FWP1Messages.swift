import Foundation

// Typed payloads for every FWP1 message, both directions.

extension FWP1 {

    enum Role: UInt8, Sendable { case phone = 1, studio = 2 }

    enum Mode: UInt8, Sendable, CaseIterable {
        case idle = 0, balance = 1, wheelsTest = 2, calibrateIMU = 3
        var wireName: String { ["idle", "balance", "wheels_test", "calibrate_imu"][Int(rawValue)] }
    }

    enum RobotStatus: UInt8, Sendable, CaseIterable {
        /// `active` (8): armed and moving, for robots that don't balance (rover, crab).
        /// 9–11: Flamy kickstand (getting up, resting on the stand, lowering onto it).
        case boot = 0, idle, armedWait, balancing, fallen, estop, wheelsTest, calibrating, active
        case gettingUp, resting, lowering
        var wireName: String {
            ["boot", "idle", "armed_wait", "balancing", "fallen", "estop", "wheels_test", "calibrating", "active",
             "getting_up", "resting", "lowering"][Int(rawValue)]
        }
    }

    enum StandMode: UInt8, Sendable, CaseIterable {
        case stow = 0, deploy = 1, auto = 2
        var wireName: String { ["stow", "deploy", "auto"][Int(rawValue)] }
    }

    /// STAND trailing `which` byte (absent = rear): which kickstand the command is for.
    enum StandWhich: UInt8, Sendable, CaseIterable {
        case rear = 0, front = 1, both = 2
        var wireName: String { ["rear", "front", "both"][Int(rawValue)] }
    }

    /// ACTUATORS phase: how the robot is getting up / lying down.
    static let phaseNames = ["none", "detect", "stand_push", "swing_up", "catch", "balance", "lower", "settle"]
    /// Skill ids (SKILL, ACTUATORS.skill_id); ids >= 32 are robot-package custom skills.
    static let skillNames: [UInt8: String] = [0: "none", 1: "balance", 2: "get_up", 3: "rest_down", 4: "turn_left",
                                              5: "turn_right", 6: "spin_in_place", 7: "drive_straight", 8: "catch"]

    /// 21-byte IMU payload (`<IhhhhhhhhB`): accel g, gyro deg/s, pitch/roll deg, accel trust 0…1.
    struct Imu: Sendable, Equatable {
        static let size = 21
        var tMs: UInt32 = 0
        var ax: Double = 0, ay: Double = 0, az: Double = 0
        var gx: Double = 0, gy: Double = 0, gz: Double = 0
        var pitch: Double = 0, roll: Double = 0
        var accelTrust: Double = 0

        func payload() -> [UInt8] {
            var w = ByteWriter()
            w.u32(tMs)
            for v in [ax * 1000, ay * 1000, az * 1000, gx * 10, gy * 10, gz * 10, pitch * 100, roll * 100] {
                w.i16(FWP1.clampI16(v))
            }
            let t = (accelTrust * 255).rounded(.toNearestOrEven)
            w.u8(UInt8(Swift.max(0, Swift.min(255, t.isNaN ? 0 : t))))
            return w.bytes
        }

        init() {}

        init(payload: [UInt8]) throws {
            guard payload.count == Self.size else { throw CodecError.badPayload("imu size \(payload.count)") }
            var r = ByteReader(payload)
            tMs = try r.u32()
            ax = Double(try r.i16()) / 1000
            ay = Double(try r.i16()) / 1000
            az = Double(try r.i16()) / 1000
            gx = Double(try r.i16()) / 10
            gy = Double(try r.i16()) / 10
            gz = Double(try r.i16()) / 10
            pitch = Double(try r.i16()) / 100
            roll = Double(try r.i16()) / 100
            accelTrust = Double(try r.u8()) / 255
        }
    }

    /// ACTUATORS payload (`<IhhhhhhBBH`, 20 bytes): thrust m/s², duty −1…1, stand deg, phase, skill;
    /// + `<hh` front stand angle / command (24 bytes) on robots with a front kickstand (nil = absent).
    struct Actuators: Sendable, Equatable {
        static let size = 20
        static let frontSize = 24
        var tMs: UInt32 = 0
        var thrustL: Double = 0, thrustR: Double = 0
        var dutyL: Double = 0, dutyR: Double = 0
        var standDeg: Double = 0, standCmdDeg: Double = 0
        var phase: UInt8 = 0
        var skillID: UInt8 = 0
        var skillTMs: Int = 0
        var frontStandDeg: Double? = nil, frontStandCmdDeg: Double? = nil

        var phaseName: String { Int(phase) < FWP1.phaseNames.count ? FWP1.phaseNames[Int(phase)] : "unknown" }
        var skillName: String { FWP1.skillNames[skillID] ?? "skill\(skillID)" }

        func payload() -> [UInt8] {
            var w = ByteWriter()
            w.u32(tMs)
            w.i16(FWP1.clampI16(thrustL * 1000))
            w.i16(FWP1.clampI16(thrustR * 1000))
            w.i16(FWP1.clampI16(Swift.max(-1, Swift.min(1, dutyL)) * 1000))
            w.i16(FWP1.clampI16(Swift.max(-1, Swift.min(1, dutyR)) * 1000))
            w.i16(FWP1.clampI16(standDeg * 100))
            w.i16(FWP1.clampI16(standCmdDeg * 100))
            w.u8(phase)
            w.u8(skillID)
            w.u16(FWP1.clampU16(Double(skillTMs)))
            if frontStandDeg != nil || frontStandCmdDeg != nil {
                w.i16(FWP1.clampI16((frontStandDeg ?? 0) * 100))
                w.i16(FWP1.clampI16((frontStandCmdDeg ?? 0) * 100))
            }
            return w.bytes
        }

        init() {}

        init(payload: [UInt8]) throws {
            guard payload.count == Self.size || payload.count == Self.frontSize else {
                throw CodecError.badPayload("actuators size \(payload.count)")
            }
            var r = ByteReader(payload)
            tMs = try r.u32()
            thrustL = Double(try r.i16()) / 1000
            thrustR = Double(try r.i16()) / 1000
            dutyL = Double(try r.i16()) / 1000
            dutyR = Double(try r.i16()) / 1000
            standDeg = Double(try r.i16()) / 100
            standCmdDeg = Double(try r.i16()) / 100
            phase = try r.u8()
            skillID = try r.u8()
            skillTMs = Int(try r.u16())
            if payload.count == Self.frontSize {
                frontStandDeg = Double(try r.i16()) / 100
                frontStandCmdDeg = Double(try r.i16()) / 100
            }
        }
    }

    struct Faults: OptionSet, Sendable, Hashable {
        let rawValue: UInt8
        static let imu = Faults(rawValue: 0x01)
        static let lowBattery = Faults(rawValue: 0x02)
        static let commandTimeout = Faults(rawValue: 0x04)
        static let tilt = Faults(rawValue: 0x08)
        static let motor = Faults(rawValue: 0x10)
        static let brownout = Faults(rawValue: 0x20)

        static let named: [(Faults, String)] = [
            (.imu, "imu"), (.lowBattery, "low_batt"), (.commandTimeout, "cmd_timeout"),
            (.tilt, "tilt"), (.motor, "motor"), (.brownout, "brownout"),
        ]
        var names: [String] { Self.named.filter { contains($0.0) }.map(\.1) }
    }

    enum AckStatus: UInt8, Sendable { case ok = 0, refused = 1, badPayload = 2, notOwner = 3, unknownSkill = 4 }

    static let boardNames: [UInt8: String] = [0: "ESP32", 1: "ESP32-S2", 2: "ESP32-S3", 3: "ESP32-C3", 4: "ESP32-C6", 255: "sim"]
    static let motorNames: [UInt8: String] = [0: "stepper", 1: "dc", 2: "servo_bus", 3: "dc_multi"]
    static let maxJoints = 64

    /// 35-byte STATE payload (`<IhhhhhiihHBBBhhH`), in engineering units.
    struct State: Sendable, Equatable {
        static let size = 35

        var tMs: UInt32 = 0
        var pitchDeg: Double = 0
        var pitchRateDps: Double = 0
        var yawRateDps: Double = 0
        var vLeft: Double = 0
        var vRight: Double = 0
        var xMm: Double = 0
        var yMm: Double = 0
        var headingDeg: Double = 0
        var vbatMv: Int = 0
        var state: UInt8 = 0
        var faults: UInt8 = 0
        var owner: UInt8 = 0
        var cmdV: Double = 0
        var cmdW: Double = 0
        var loopUs: Int = 0

        var status: RobotStatus? { RobotStatus(rawValue: state) }
        var faultSet: Faults { Faults(rawValue: faults) }

        func payload() -> [UInt8] {
            var w = ByteWriter()
            w.u32(tMs)
            w.i16(FWP1.clampI16(pitchDeg * 100))
            w.i16(FWP1.clampI16(pitchRateDps * 10))
            w.i16(FWP1.clampI16(yawRateDps * 10))
            w.i16(FWP1.clampI16(vLeft))
            w.i16(FWP1.clampI16(vRight))
            w.i32(FWP1.clampI32(xMm))
            w.i32(FWP1.clampI32(yMm))
            w.i16(FWP1.clampI16(FWP1.wrapDegrees(headingDeg) * 100))
            w.u16(FWP1.clampU16(Double(vbatMv)))
            w.u8(state)
            w.u8(faults)
            w.u8(owner)
            w.i16(FWP1.clampI16(cmdV))
            w.i16(FWP1.clampI16(cmdW))
            w.u16(FWP1.clampU16(Double(loopUs)))
            return w.bytes
        }

        init() {}

        init(payload: [UInt8]) throws {
            guard payload.count == Self.size else { throw CodecError.badPayload("state size \(payload.count)") }
            var r = ByteReader(payload)
            tMs = try r.u32()
            pitchDeg = Double(try r.i16()) / 100
            pitchRateDps = Double(try r.i16()) / 10
            yawRateDps = Double(try r.i16()) / 10
            vLeft = Double(try r.i16())
            vRight = Double(try r.i16())
            xMm = Double(try r.i32())
            yMm = Double(try r.i32())
            headingDeg = Double(try r.i16()) / 100
            vbatMv = Int(try r.u16())
            state = try r.u8()
            faults = try r.u8()
            owner = try r.u8()
            cmdV = Double(try r.i16())
            cmdW = Double(try r.i16())
            loopUs = Int(try r.u16())
        }
    }

    struct Info: Sendable, Equatable {
        var proto: UInt8
        var board: UInt8
        var motor: UInt8
        var caps: UInt8
        var firmware: String
        var name: String

        var boardName: String { FWP1.boardNames[board] ?? String(board) }
        var motorName: String { FWP1.motorNames[motor] ?? String(motor) }
    }

    /// Every message, decoded. `payload()` re-encodes byte-for-byte.
    enum Message: Sendable, Equatable {
        case heartbeat(tMs: UInt32)
        case hello(role: UInt8, name: String)
        case drive(vMmS: Int16, wMradS: Int16, ttlMs: UInt16)
        case estop
        case arm(Bool)
        case mode(UInt8)
        case claim(force: Bool)
        /// Holonomic drive (crab sidesteps). Robots that can't strafe ignore vy.
        case drive3(vxMmS: Int16, vyMmS: Int16, wMradS: Int16, ttlMs: UInt16)
        case paramSet(id: UInt8, value: Float)
        case paramGet(id: UInt8)
        case paramSave
        case wifiSet(ssid: [UInt8], password: [UInt8])
        case emoteLED(r: UInt8, g: UInt8, b: UInt8, pattern: UInt8)
        case state(State)
        case param(id: UInt8, value: Float)
        case info(Info)
        case log(level: UInt8, text: String)
        case ack(ackedType: UInt8, ackedSeq: UInt8, status: UInt8)
        /// Joint angles in mrad, order from the robot manifest `joints:` list.
        case joints(mrad: [Int16])
        /// Kickstand: mode 0 stow, 1 deploy, 2 auto; rest angle from the ground in cdeg (0 = param);
        /// which 0 rear (sent as the 3-byte legacy payload), 1 front, 2 both.
        case stand(mode: UInt8, angleCdeg: Int16, which: UInt8)
        /// Skill start (action 1) / stop (0); arg is skill-specific (turn cdeg, distance mm).
        case skill(id: UInt8, action: UInt8, arg: Int16)
        case imu(Imu)
        case actuators(Actuators)

        var type: MessageType {
            switch self {
            case .heartbeat: .heartbeat
            case .hello: .hello
            case .drive: .drive
            case .estop: .estop
            case .arm: .arm
            case .mode: .mode
            case .claim: .claim
            case .drive3: .drive3
            case .paramSet: .paramSet
            case .paramGet: .paramGet
            case .paramSave: .paramSave
            case .wifiSet: .wifiSet
            case .emoteLED: .emoteLED
            case .state: .state
            case .param: .param
            case .info: .info
            case .log: .log
            case .ack: .ack
            case .joints: .joints
            case .stand: .stand
            case .skill: .skill
            case .imu: .imu
            case .actuators: .actuators
            }
        }

        func payload() -> [UInt8] {
            var w = ByteWriter()
            switch self {
            case .heartbeat(let t): w.u32(t)
            case .hello(let role, let name): w.u8(role); w.name16(name)
            case .drive(let v, let wr, let ttl): w.i16(v); w.i16(wr); w.u16(ttl)
            case .estop, .paramSave: break
            case .arm(let on): w.u8(on ? 1 : 0)
            case .mode(let m): w.u8(m)
            case .claim(let force): w.u8(force ? 1 : 0)
            case .paramSet(let id, let value), .param(let id, let value): w.u8(id); w.f32(value)
            case .paramGet(let id): w.u8(id)
            case .wifiSet(let ssid, let pass):
                w.u8(UInt8(ssid.count)); w.raw(ssid); w.u8(UInt8(pass.count)); w.raw(pass)
            case .emoteLED(let r, let g, let b, let p): w.u8(r); w.u8(g); w.u8(b); w.u8(p)
            case .state(let s): return s.payload()
            case .info(let i):
                w.u8(i.proto); w.u8(i.board); w.u8(i.motor); w.u8(i.caps); w.name16(i.firmware); w.name16(i.name)
            case .log(let level, let text):
                w.u8(level); w.raw(Array(text.utf8.prefix(FWP1.maxPayload - 1)))
            case .ack(let t, let s, let st): w.u8(t); w.u8(s); w.u8(st)
            case .drive3(let vx, let vy, let wr, let ttl): w.i16(vx); w.i16(vy); w.i16(wr); w.u16(ttl)
            case .joints(let mrad):
                let n = Swift.min(mrad.count, FWP1.maxJoints)
                w.u8(UInt8(n))
                for a in mrad.prefix(n) { w.i16(a) }
            case .stand(let mode, let angle, let which):
                w.u8(mode); w.i16(angle)
                if which != 0 { w.u8(which) }
            case .skill(let id, let action, let arg): w.u8(id); w.u8(action); w.i16(arg)
            case .imu(let m): return m.payload()
            case .actuators(let a): return a.payload()
            }
            return w.bytes
        }

        init(frame: Frame) throws {
            guard let type = frame.messageType else { throw CodecError.badPayload("unknown type \(frame.type)") }
            var r = ByteReader(frame.payload)
            switch type {
            case .heartbeat: self = .heartbeat(tMs: try r.u32())
            case .hello: self = .hello(role: try r.u8(), name: try r.name16())
            case .drive: self = .drive(vMmS: try r.i16(), wMradS: try r.i16(), ttlMs: try r.u16())
            case .estop: self = .estop
            case .arm: self = .arm(try r.u8() != 0)
            case .mode: self = .mode(try r.u8())
            case .claim: self = .claim(force: try r.u8() != 0)
            case .paramSet: self = .paramSet(id: try r.u8(), value: try r.f32())
            case .paramGet: self = .paramGet(id: try r.u8())
            case .paramSave: self = .paramSave
            case .wifiSet:
                let ssid = try r.take(Int(try r.u8()))
                let pass = try r.take(Int(try r.u8()))
                self = .wifiSet(ssid: ssid, password: pass)
            case .emoteLED: self = .emoteLED(r: try r.u8(), g: try r.u8(), b: try r.u8(), pattern: try r.u8())
            case .state: self = .state(try State(payload: frame.payload))
            case .param: self = .param(id: try r.u8(), value: try r.f32())
            case .info:
                self = .info(Info(proto: try r.u8(), board: try r.u8(), motor: try r.u8(), caps: try r.u8(),
                                  firmware: try r.name16(), name: try r.name16()))
            case .log:
                let level = try r.u8()
                self = .log(level: level, text: String(decoding: r.rest(), as: UTF8.self))
            case .ack: self = .ack(ackedType: try r.u8(), ackedSeq: try r.u8(), status: try r.u8())
            case .drive3:
                guard frame.payload.count == 8 else { throw CodecError.badPayload("drive3 size \(frame.payload.count)") }
                self = .drive3(vxMmS: try r.i16(), vyMmS: try r.i16(), wMradS: try r.i16(), ttlMs: try r.u16())
            case .joints:
                let n = Int(try r.u8())
                guard n <= FWP1.maxJoints, frame.payload.count == 1 + 2 * n else {
                    throw CodecError.badPayload("joints size \(frame.payload.count) for \(n)")
                }
                var mrad: [Int16] = []
                mrad.reserveCapacity(n)
                for _ in 0..<n { mrad.append(try r.i16()) }
                self = .joints(mrad: mrad)
            case .stand:
                guard frame.payload.count == 3 || frame.payload.count == 4 else {
                    throw CodecError.badPayload("stand size \(frame.payload.count)")
                }
                let mode = try r.u8(), angle = try r.i16()
                self = .stand(mode: mode, angleCdeg: angle, which: frame.payload.count == 4 ? try r.u8() : 0)
            case .skill:
                guard frame.payload.count == 4 else { throw CodecError.badPayload("skill size \(frame.payload.count)") }
                self = .skill(id: try r.u8(), action: try r.u8(), arg: try r.i16())
            case .imu: self = .imu(try Imu(payload: frame.payload))
            case .actuators: self = .actuators(try Actuators(payload: frame.payload))
            }
        }
    }
}

// MARK: - Payload builders (match the Python reference helpers)

extension FWP1.Message {
    /// `drive(v_mm_s, w_mrad_s, ttl_ms)` with Python's clamping/rounding.
    static func driveCommand(vMmS: Double, wMradS: Double, ttlMs: Int = 300) -> Self {
        .drive(vMmS: FWP1.clampI16(vMmS), wMradS: FWP1.clampI16(wMradS),
               ttlMs: UInt16(Swift.max(0, Swift.min(1000, ttlMs))))
    }

    /// `drive3(vx_mm_s, vy_mm_s, w_mrad_s, ttl_ms)` with Python's clamping/rounding.
    static func drive3Command(vxMmS: Double, vyMmS: Double, wMradS: Double, ttlMs: Int = 300) -> Self {
        .drive3(vxMmS: FWP1.clampI16(vxMmS), vyMmS: FWP1.clampI16(vyMmS), wMradS: FWP1.clampI16(wMradS),
                ttlMs: UInt16(Swift.max(0, Swift.min(1000, ttlMs))))
    }

    /// `joints(angles_rad)`: radians → i16 mrad (half-to-even), at most 64 joints.
    static func jointsCommand(radians: [Double]) -> Self {
        .joints(mrad: radians.prefix(FWP1.maxJoints).map { FWP1.clampI16($0 * 1000) })
    }

    /// Joint angles in radians (as `protocol.to_dict` reports them).
    var jointRadians: [Double]? {
        if case .joints(let mrad) = self { return mrad.map { Double($0) / 1000 } }
        return nil
    }

    /// `stand(mode, angle_cdeg, which)` with Python's clamping/rounding.
    static func standCommand(_ mode: FWP1.StandMode, restDeg: Double = 0, which: FWP1.StandWhich = .rear) -> Self {
        .stand(mode: mode.rawValue, angleCdeg: FWP1.clampI16(restDeg * 100), which: which.rawValue)
    }

    /// `skill(id, action, arg)` with Python's clamping/rounding.
    static func skillCommand(id: UInt8, start: Bool = true, arg: Double = 0) -> Self {
        .skill(id: id, action: start ? 1 : 0, arg: FWP1.clampI16(arg))
    }

    static func wifi(ssid: String, password: String) -> Self {
        .wifiSet(ssid: Array(ssid.utf8.prefix(32)), password: Array(password.utf8.prefix(64)))
    }

    func frame(seq: UInt8, src: FWP1.Source) throws -> [UInt8] {
        try FWP1.encode(type, payload: payload(), seq: seq, src: src)
    }
}
