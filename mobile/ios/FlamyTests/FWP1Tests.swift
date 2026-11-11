import Foundation
import Testing
@testable import Flamy

// Checks the Swift FWP1 codec byte-for-byte against protocol/test_vectors.json (bundled as a
// test resource straight from the protocol folder, so the vectors can never drift).

private final class BundleToken {}

/// A minimal JSON value, so vectors can be `Sendable` test arguments.
enum JSONValue: Decodable, Sendable, Equatable {
    case number(Double), string(String), bool(Bool), array([JSONValue]), object([String: JSONValue]), null

    init(from decoder: Decoder) throws {
        let c = try decoder.singleValueContainer()
        if c.decodeNil() { self = .null }
        else if let b = try? c.decode(Bool.self) { self = .bool(b) }
        else if let n = try? c.decode(Double.self) { self = .number(n) }
        else if let s = try? c.decode(String.self) { self = .string(s) }
        else if let a = try? c.decode([JSONValue].self) { self = .array(a) }
        else { self = .object(try c.decode([String: JSONValue].self)) }
    }

    var double: Double? { if case .number(let n) = self { n } else { nil } }
    var string: String? { if case .string(let s) = self { s } else { nil } }
    var array: [JSONValue]? { if case .array(let a) = self { a } else { nil } }
}

struct Vector: Decodable, Sendable, CustomTestStringConvertible {
    let name: String
    let type: UInt8
    let seq: UInt8
    let src: UInt8
    let payload_hex: String
    let frame_hex: String
    let decoded: [String: JSONValue]

    var testDescription: String { name }
    var payload: [UInt8] { Hex.bytes(payload_hex) }
    var frame: [UInt8] { Hex.bytes(frame_hex) }

    func number(_ key: String) throws -> Double { try #require(decoded[key]?.double, "missing \(key)") }
}

struct VectorFile: Decodable, Sendable {
    struct COBS: Decodable, Sendable { let in_hex: String; let out_hex: String }
    let crc_check_123456789: String
    let cobs_example: COBS
    let vectors: [Vector]

    struct MissingResource: Error {}

    static func load() throws -> VectorFile {
        guard let url = Bundle(for: BundleToken.self).url(forResource: "test_vectors", withExtension: "json") else {
            throw MissingResource()   // test_vectors.json must be bundled with FlamyTests (see project.yml)
        }
        return try JSONDecoder().decode(VectorFile.self, from: Data(contentsOf: url))
    }

    static let shared: VectorFile? = try? load()
}

enum Hex {
    static func bytes(_ hex: String) -> [UInt8] {
        var out: [UInt8] = []
        var index = hex.startIndex
        while index < hex.endIndex, let next = hex.index(index, offsetBy: 2, limitedBy: hex.endIndex) {
            if let byte = UInt8(hex[index..<next], radix: 16) { out.append(byte) }
            index = next
        }
        return out
    }
}

@Suite("FWP1 protocol vectors")
struct FWP1Tests {

    @Test("vector file is bundled and complete")
    func vectorFileIsBundledAndComplete() throws {
        let file = try VectorFile.load()
        #expect(file.vectors.count == 25)
        #expect(Set(file.vectors.map(\.type)) == Set(FWP1.MessageType.allCases.map(\.rawValue)))
    }

    @Test("CRC-16 CCITT-FALSE check value")
    func crc16CcittfalseCheckValue() throws {
        let file = try VectorFile.load()
        let crc = FWP1.crc16(Array("123456789".utf8))
        #expect(String(format: "0x%04X", crc) == file.crc_check_123456789)
        #expect(crc == 0x29B1)
    }

    @Test("COBS example")
    func cobsExample() throws {
        let file = try VectorFile.load()
        #expect(FWP1.cobsEncode(Hex.bytes(file.cobs_example.in_hex)) == Hex.bytes(file.cobs_example.out_hex))
    }

    @Test("encodes frame byte-for-byte", arguments: VectorFile.shared?.vectors ?? [])
    func encodesFrameByteforbyte(_ v: Vector) throws {
        let frame = try FWP1.encode(type: v.type, payload: v.payload, seq: v.seq, src: v.src)
        #expect(frame == v.frame)
    }

    @Test("decodes frame header and payload", arguments: VectorFile.shared?.vectors ?? [])
    func decodesFrameHeaderAndPayload(_ v: Vector) throws {
        let frame = try FWP1.decode(v.frame)
        #expect(frame.type == v.type)
        #expect(frame.seq == v.seq)
        #expect(frame.src == v.src)
        #expect(frame.payload == v.payload)
        // Also from a Data slice with a non-zero start index.
        let padded = Data([0xAA] + v.frame)
        #expect(try FWP1.decode(padded.dropFirst()) == frame)
    }

    @Test("typed message round-trips", arguments: VectorFile.shared?.vectors ?? [])
    func typedMessageRoundtrips(_ v: Vector) throws {
        let message = try FWP1.Message(frame: FWP1.decode(v.frame))
        #expect(message.type.rawValue == v.type)
        #expect(message.payload() == v.payload)
        #expect(message.type.wireName == v.decoded["type"]?.string)
    }

    @Test("builders reproduce the payload from decoded fields", arguments: VectorFile.shared?.vectors ?? [])
    func buildersReproduceThePayloadFromDecodedFields(_ v: Vector) throws {
        let built = try Self.build(v)
        #expect(built.payload() == v.payload)
    }

    @Test("decoded fields match the reference", arguments: VectorFile.shared?.vectors ?? [])
    func decodedFieldsMatchTheReference(_ v: Vector) throws {
        let message = try FWP1.Message(frame: FWP1.decode(v.frame))
        switch message {
        case .state(let s):
            #expect(Double(s.tMs) == (try v.number("t_ms")))
            #expect(abs(s.pitchDeg - (try v.number("pitch_deg"))) < 1e-9)
            #expect(abs(s.pitchRateDps - (try v.number("pitch_rate_dps"))) < 1e-9)
            #expect(abs(s.yawRateDps - (try v.number("yaw_rate_dps"))) < 1e-9)
            #expect(s.vLeft == (try v.number("v_left")))
            #expect(s.vRight == (try v.number("v_right")))
            #expect(s.xMm == (try v.number("x_mm")))
            #expect(s.yMm == (try v.number("y_mm")))
            #expect(abs(s.headingDeg - (try v.number("heading_deg"))) < 1e-9)
            #expect(Double(s.vbatMv) == (try v.number("vbat_mv")))
            #expect(Double(s.state) == (try v.number("state")))
            #expect(Double(s.faults) == (try v.number("faults")))
            #expect(Double(s.owner) == (try v.number("owner")))
            #expect(s.cmdV == (try v.number("cmd_v")))
            #expect(s.cmdW == (try v.number("cmd_w")))
            #expect(Double(s.loopUs) == (try v.number("loop_us")))
            #expect(s.status?.wireName == v.decoded["state_name"]?.string)
            #expect(s.faultSet.names == (v.decoded["fault_names"]?.array ?? []).compactMap(\.string))
        case .param(let id, let value), .paramSet(let id, let value):
            #expect(Double(id) == (try v.number("id")))
            #expect(abs(Double(value) - (try v.number("value"))) < 1e-6)
            #expect(ParamSpec.byID[id]?.name == v.decoded["name"]?.string)
        case .info(let i):
            #expect(Double(i.proto) == (try v.number("proto")))
            #expect(i.boardName == v.decoded["board"]?.string)
            #expect(i.motorName == v.decoded["motor"]?.string)
            #expect(Double(i.caps) == (try v.number("caps")))
            #expect(i.firmware == v.decoded["fw"]?.string)
            #expect(i.name == v.decoded["name"]?.string)
        case .log(let level, let text):
            #expect(Double(level) == (try v.number("level")))
            #expect(text == v.decoded["text"]?.string)
        case .ack(let t, let s, let st):
            #expect(Double(t) == (try v.number("acked_type")))
            #expect(Double(s) == (try v.number("acked_seq")))
            #expect(Double(st) == (try v.number("status")))
        case .drive(let vel, let w, let ttl):
            #expect(Double(vel) == (try v.number("v_mm_s")))
            #expect(Double(w) == (try v.number("w_mrad_s")))
            #expect(Double(ttl) == (try v.number("ttl_ms")))
        case .drive3(let vx, let vy, let w, let ttl):
            #expect(Double(vx) == (try v.number("vx_mm_s")))
            #expect(Double(vy) == (try v.number("vy_mm_s")))
            #expect(Double(w) == (try v.number("w_mrad_s")))
            #expect(Double(ttl) == (try v.number("ttl_ms")))
        case .joints(let mrad):
            #expect(Double(mrad.count) == (try v.number("count")))
            let expected = (v.decoded["angles_rad"]?.array ?? []).compactMap(\.double)
            #expect(expected.count == mrad.count)
            for (got, want) in zip(message.jointRadians ?? [], expected) { #expect(abs(got - want) < 1e-9) }
        case .heartbeat(let t):
            #expect(Double(t) == (try v.number("t_ms")))
        case .hello(let role, let name):
            #expect(Double(role) == (try v.number("role")))
            #expect(name == v.decoded["name"]?.string)
        case .arm(let on):
            #expect((on ? 1.0 : 0.0) == (try v.number("value")))
        case .mode(let m):
            #expect(Double(m) == (try v.number("value")))
        case .claim(let force):
            #expect((force ? 1.0 : 0.0) == (try v.number("value")))
        case .paramGet(let id):
            #expect(Double(id) == (try v.number("value")))
        case .stand(let mode, let angle, let which):
            #expect(Double(mode) == (try v.number("mode")))
            #expect(Double(angle) == (try v.number("angle_cdeg")))
            #expect(FWP1.StandMode(rawValue: mode)?.wireName == v.decoded["mode_name"]?.string)
            #expect(Double(which) == (try v.number("which")))
            #expect(FWP1.StandWhich(rawValue: which)?.wireName == v.decoded["which_name"]?.string)
        case .skill(let id, let action, let arg):
            #expect(Double(id) == (try v.number("skill_id")))
            #expect(Double(action) == (try v.number("action")))
            #expect(Double(arg) == (try v.number("arg")))
            #expect(FWP1.skillNames[id] == v.decoded["skill"]?.string)
        case .imu(let m):
            #expect(Double(m.tMs) == (try v.number("t_ms")))
            for (got, key) in [(m.ax, "ax"), (m.ay, "ay"), (m.az, "az"), (m.gx, "gx"), (m.gy, "gy"), (m.gz, "gz"),
                               (m.pitch, "pitch"), (m.roll, "roll"), (m.accelTrust, "accel_trust")] {
                #expect(abs(got - (try v.number(key))) < 1e-9)
            }
        case .actuators(let a):
            #expect(Double(a.tMs) == (try v.number("t_ms")))
            for (got, key) in [(a.thrustL, "thrust_l"), (a.thrustR, "thrust_r"), (a.dutyL, "duty_l"), (a.dutyR, "duty_r"),
                               (a.standDeg, "stand_deg"), (a.standCmdDeg, "stand_cmd_deg")] {
                #expect(abs(got - (try v.number(key))) < 1e-9)
            }
            #expect(Double(a.phase) == (try v.number("phase")))
            #expect(a.phaseName == v.decoded["phase_name"]?.string)
            #expect(a.skillName == v.decoded["skill"]?.string)
            #expect(Double(a.skillTMs) == (try v.number("skill_t_ms")))
            if v.decoded["front_stand_deg"]?.double != nil {   // 24-byte payload (front kickstand)
                #expect(abs((a.frontStandDeg ?? .nan) - (try v.number("front_stand_deg"))) < 1e-9)
                #expect(abs((a.frontStandCmdDeg ?? .nan) - (try v.number("front_stand_cmd_deg"))) < 1e-9)
            } else {                                            // 20-byte payload: no front stand
                #expect(a.frontStandDeg == nil && a.frontStandCmdDeg == nil)
            }
        case .estop, .paramSave, .wifiSet, .emoteLED:
            break   // the reference decodes no fields for these
        }
    }

    @Test("rejects a corrupted frame", arguments: VectorFile.shared?.vectors ?? [])
    func rejectsACorruptedFrame(_ v: Vector) {
        var bad = v.frame
        bad[bad.count - 1] ^= 0xFF
        #expect(throws: FWP1.CodecError.crcMismatch) { try FWP1.decode(bad) }
        #expect(throws: FWP1.CodecError.lengthMismatch) { try FWP1.decode(v.frame.dropLast()) }
        var wrongMagic = v.frame
        wrongMagic[0] = 0xF2
        #expect(throws: FWP1.CodecError.badMagicOrVersion) { try FWP1.decode(wrongMagic) }
    }

    @Test("rejects oversize payloads")
    func rejectsOversizePayloads() {
        #expect(throws: FWP1.CodecError.payloadTooLong(233)) {
            try FWP1.encode(type: 0x83, payload: Array(repeating: 1, count: 233), seq: 0, src: 3)
        }
    }

    @Test("drive builder clamps and rounds like Python")
    func driveBuilderClampsAndRoundsLikePython() {
        // round(2.5) == 2 and round(-0.5) == 0 in Python (half-to-even).
        #expect(FWP1.Message.driveCommand(vMmS: 2.5, wMradS: -0.5, ttlMs: 5000) == .drive(vMmS: 2, wMradS: 0, ttlMs: 1000))
        #expect(FWP1.Message.driveCommand(vMmS: 1e9, wMradS: -1e9, ttlMs: -3) == .drive(vMmS: 32767, wMradS: -32768, ttlMs: 0))
    }

    @Test("drive3 and joints builders clamp like Python")
    func drive3AndJointsBuildersClampLikePython() throws {
        #expect(FWP1.Message.drive3Command(vxMmS: 0.5, vyMmS: 1e9, wMradS: -2.5, ttlMs: 9999)
                == .drive3(vxMmS: 0, vyMmS: 32767, wMradS: -2, ttlMs: 1000))
        let many = FWP1.Message.jointsCommand(radians: Array(repeating: 0.0025, count: 80))
        #expect(many.payload().count == 1 + 2 * 64)
        #expect(many.payload()[0] == 64)
        #expect(many.payload()[1] == 2)   // 2.5 mrad → 2 (half-to-even)
        // a truncated JOINTS payload is rejected
        let frame = FWP1.Frame(type: 0x85, seq: 0, src: 4, payload: [2, 1, 0, 2])
        #expect(throws: FWP1.CodecError.self) { try FWP1.Message(frame: frame) }
    }

    /// Rebuild each message with the app's own builders from the reference's decoded fields.
    static func build(_ v: Vector) throws -> FWP1.Message {
        let type = try #require(FWP1.MessageType(rawValue: v.type))
        switch type {
        case .heartbeat: return .heartbeat(tMs: UInt32(try v.number("t_ms")))
        case .hello: return .hello(role: UInt8(try v.number("role")), name: try #require(v.decoded["name"]?.string))
        case .drive: return .driveCommand(vMmS: try v.number("v_mm_s"), wMradS: try v.number("w_mrad_s"), ttlMs: Int(try v.number("ttl_ms")))
        case .drive3:
            return .drive3Command(vxMmS: try v.number("vx_mm_s"), vyMmS: try v.number("vy_mm_s"),
                                  wMradS: try v.number("w_mrad_s"), ttlMs: Int(try v.number("ttl_ms")))
        case .joints:
            return .jointsCommand(radians: (v.decoded["angles_rad"]?.array ?? []).compactMap(\.double))
        case .estop: return .estop
        case .arm: return .arm(try v.number("value") != 0)
        case .mode: return .mode(UInt8(try v.number("value")))
        case .claim: return .claim(force: try v.number("value") != 0)
        case .paramSet: return .paramSet(id: UInt8(try v.number("id")), value: Float(try v.number("value")))
        case .paramGet: return .paramGet(id: UInt8(try v.number("value")))
        case .paramSave: return .paramSave
        case .wifiSet: return .wifi(ssid: "HomeNet", password: "s3cret!")          // inputs from protocol.py _vectors()
        case .emoteLED: return .emoteLED(r: 255, g: 96, b: 32, pattern: 1)        // inputs from protocol.py _vectors()
        case .stand:
            return .standCommand(try #require(FWP1.StandMode(rawValue: UInt8(try v.number("mode")))),
                                 restDeg: try v.number("angle_cdeg") / 100,
                                 which: try #require(FWP1.StandWhich(rawValue: UInt8(try v.number("which")))))
        case .skill:
            return .skillCommand(id: UInt8(try v.number("skill_id")), start: try v.number("action") != 0,
                                 arg: try v.number("arg"))
        case .imu:
            var m = FWP1.Imu()
            m.tMs = UInt32(try v.number("t_ms"))
            m.ax = try v.number("ax"); m.ay = try v.number("ay"); m.az = try v.number("az")
            m.gx = try v.number("gx"); m.gy = try v.number("gy"); m.gz = try v.number("gz")
            m.pitch = try v.number("pitch"); m.roll = try v.number("roll")
            m.accelTrust = try v.number("accel_trust")
            return .imu(m)
        case .actuators:
            var a = FWP1.Actuators()
            a.tMs = UInt32(try v.number("t_ms"))
            a.thrustL = try v.number("thrust_l"); a.thrustR = try v.number("thrust_r")
            a.dutyL = try v.number("duty_l"); a.dutyR = try v.number("duty_r")
            a.standDeg = try v.number("stand_deg"); a.standCmdDeg = try v.number("stand_cmd_deg")
            a.phase = UInt8(try v.number("phase")); a.skillID = UInt8(try v.number("skill_id"))
            a.skillTMs = Int(try v.number("skill_t_ms"))
            a.frontStandDeg = v.decoded["front_stand_deg"]?.double
            a.frontStandCmdDeg = v.decoded["front_stand_cmd_deg"]?.double
            return .actuators(a)
        case .state:
            var s = FWP1.State()
            s.tMs = UInt32(try v.number("t_ms"))
            s.pitchDeg = try v.number("pitch_deg")
            s.pitchRateDps = try v.number("pitch_rate_dps")
            s.yawRateDps = try v.number("yaw_rate_dps")
            s.vLeft = try v.number("v_left")
            s.vRight = try v.number("v_right")
            s.xMm = try v.number("x_mm")
            s.yMm = try v.number("y_mm")
            s.headingDeg = try v.number("heading_deg")
            s.vbatMv = Int(try v.number("vbat_mv"))
            s.state = UInt8(try v.number("state"))
            s.faults = UInt8(try v.number("faults"))
            s.owner = UInt8(try v.number("owner"))
            s.cmdV = try v.number("cmd_v")
            s.cmdW = try v.number("cmd_w")
            s.loopUs = Int(try v.number("loop_us"))
            return .state(s)
        case .param: return .param(id: UInt8(try v.number("id")), value: Float(try v.number("value")))
        case .info:
            let boards = Dictionary(uniqueKeysWithValues: FWP1.boardNames.map { ($1, $0) })
            let motors = Dictionary(uniqueKeysWithValues: FWP1.motorNames.map { ($1, $0) })
            return .info(FWP1.Info(proto: UInt8(try v.number("proto")),
                                   board: try #require(boards[try #require(v.decoded["board"]?.string)]),
                                   motor: try #require(motors[try #require(v.decoded["motor"]?.string)]),
                                   caps: UInt8(try v.number("caps")),
                                   firmware: try #require(v.decoded["fw"]?.string),
                                   name: try #require(v.decoded["name"]?.string)))
        case .log: return .log(level: UInt8(try v.number("level")), text: try #require(v.decoded["text"]?.string))
        case .ack:
            return .ack(ackedType: UInt8(try v.number("acked_type")), ackedSeq: UInt8(try v.number("acked_seq")),
                        status: UInt8(try v.number("status")))
        }
    }
}
