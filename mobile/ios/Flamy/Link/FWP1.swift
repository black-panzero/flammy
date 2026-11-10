import Foundation

/// Flamy Wire Protocol v1 (see protocol/PROTOCOL.md).
///
/// Pure value code with no actor isolation, so it can be used from the BLE queue, the
/// UDP queue, the simulator and tests alike. The byte layout mirrors the Python reference
/// (`studio/perceptx_studio/protocol.py`) exactly, including Python's round-half-to-even.
enum FWP1 {
    static let magic: UInt8 = 0xF1
    static let version: UInt8 = 0x01
    static let headerSize = 6
    static let maxPayload = 232
    static let maxFrame = 240

    enum Source: UInt8, Sendable, CaseIterable {
        case phone = 1, studio = 2, robot = 3, simRobot = 4, gamepad = 5
    }

    enum MessageType: UInt8, Sendable, CaseIterable {
        case heartbeat = 0x01, hello = 0x02
        case drive = 0x10, estop = 0x11, arm = 0x12, mode = 0x13, claim = 0x14, drive3 = 0x15
        case stand = 0x16, skill = 0x17
        case paramSet = 0x20, paramGet = 0x21, paramSave = 0x22, wifiSet = 0x23, emoteLED = 0x24
        case state = 0x80, param = 0x81, info = 0x82, log = 0x83, ack = 0x84, joints = 0x85
        case imu = 0x86, actuators = 0x87

        /// Snake-case name used by the Python reference and the Studio JSON API.
        var wireName: String {
            switch self {
            case .heartbeat: "heartbeat"
            case .hello: "hello"
            case .drive: "drive"
            case .estop: "estop"
            case .arm: "arm"
            case .mode: "mode"
            case .claim: "claim"
            case .drive3: "drive3"
            case .paramSet: "param_set"
            case .paramGet: "param_get"
            case .paramSave: "param_save"
            case .wifiSet: "wifi_set"
            case .emoteLED: "emote_led"
            case .state: "state"
            case .param: "param"
            case .info: "info"
            case .log: "log"
            case .ack: "ack"
            case .joints: "joints"
            case .stand: "stand"
            case .skill: "skill"
            case .imu: "imu"
            case .actuators: "actuators"
            }
        }
    }

    struct Frame: Sendable, Equatable {
        var type: UInt8
        var seq: UInt8
        var src: UInt8
        var payload: [UInt8]

        var messageType: MessageType? { MessageType(rawValue: type) }
    }

    enum CodecError: Error, Equatable {
        case payloadTooLong(Int)
        case shortFrame
        case badMagicOrVersion
        case lengthMismatch
        case crcMismatch
        case badPayload(String)
    }

    // MARK: CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0)

    static func crc16<S: Sequence>(_ bytes: S) -> UInt16 where S.Element == UInt8 {
        var crc: UInt16 = 0xFFFF
        for byte in bytes {
            crc ^= UInt16(byte) << 8
            for _ in 0..<8 {
                crc = (crc & 0x8000) != 0 ? (crc << 1) ^ 0x1021 : crc << 1
            }
        }
        return crc
    }

    // MARK: Frame encode / decode

    /// Builds one frame: header, payload, CRC (little-endian) over header + payload.
    static func encode(type: UInt8, payload: [UInt8] = [], seq: UInt8, src: UInt8) throws -> [UInt8] {
        guard payload.count <= maxPayload else { throw CodecError.payloadTooLong(payload.count) }
        var bytes: [UInt8] = [magic, version, type, seq, src, UInt8(payload.count)]
        bytes.append(contentsOf: payload)
        let crc = crc16(bytes)
        bytes.append(UInt8(truncatingIfNeeded: crc))
        bytes.append(UInt8(truncatingIfNeeded: crc >> 8))
        return bytes
    }

    static func encode(_ type: MessageType, payload: [UInt8] = [], seq: UInt8, src: Source) throws -> [UInt8] {
        try encode(type: type.rawValue, payload: payload, seq: seq, src: src.rawValue)
    }

    static func decode<C: Collection>(_ input: C) throws -> Frame where C.Element == UInt8 {
        // Copy into a zero-based array: Data slices do not start at index 0.
        let frame = Array(input)
        guard frame.count >= headerSize + 2 else { throw CodecError.shortFrame }
        guard frame[0] == magic, frame[1] == version else { throw CodecError.badMagicOrVersion }
        let length = Int(frame[5])
        guard frame.count == headerSize + length + 2 else { throw CodecError.lengthMismatch }
        let stored = UInt16(frame[headerSize + length]) | (UInt16(frame[headerSize + length + 1]) << 8)
        guard stored == crc16(frame[0..<(headerSize + length)]) else { throw CodecError.crcMismatch }
        return Frame(type: frame[2], seq: frame[3], src: frame[4],
                     payload: Array(frame[headerSize..<(headerSize + length)]))
    }

    // MARK: COBS (USB serial framing; included so every vector in test_vectors.json is covered)

    static func cobsEncode(_ data: [UInt8]) -> [UInt8] {
        var out: [UInt8] = [0]
        var codeIndex = 0
        var code: UInt8 = 1
        for byte in data {
            if byte == 0 {
                out[codeIndex] = code
                codeIndex = out.count
                out.append(0)
                code = 1
            } else {
                out.append(byte)
                code += 1
                if code == 0xFF {
                    out[codeIndex] = code
                    codeIndex = out.count
                    out.append(0)
                    code = 1
                }
            }
        }
        out[codeIndex] = code
        out.append(0)
        return out
    }

    // MARK: Python-compatible numeric helpers

    /// `max(-32768, min(32767, int(round(x))))` — Python's round() is half-to-even.
    static func clampI16(_ x: Double) -> Int16 {
        guard x.isFinite else { return x.isNaN ? 0 : (x > 0 ? .max : .min) }
        let r = x.rounded(.toNearestOrEven)
        return Int16(Swift.max(-32768, Swift.min(32767, r)))
    }

    static func clampI32(_ x: Double) -> Int32 {
        guard x.isFinite else { return x.isNaN ? 0 : (x > 0 ? .max : .min) }
        let r = x.rounded(.toNearestOrEven)
        return Int32(Swift.max(Double(Int32.min), Swift.min(Double(Int32.max), r)))
    }

    /// `max(0, min(65535, int(x)))` — Python's int() truncates toward zero.
    static func clampU16(_ x: Double) -> UInt16 {
        guard x.isFinite else { return x.isNaN ? 0 : (x > 0 ? .max : 0) }
        return UInt16(Swift.max(0, Swift.min(65535, x.rounded(.towardZero))))
    }

    /// Python `((h + 180) % 360) - 180` (floor modulo).
    static func wrapDegrees(_ h: Double) -> Double {
        let m = (h + 180).truncatingRemainder(dividingBy: 360)
        return (m < 0 ? m + 360 : m) - 180
    }
}

// MARK: - Little-endian byte writer / reader

struct ByteWriter {
    private(set) var bytes: [UInt8] = []

    mutating func u8(_ v: UInt8) { bytes.append(v) }
    mutating func u16(_ v: UInt16) {
        bytes.append(UInt8(truncatingIfNeeded: v))
        bytes.append(UInt8(truncatingIfNeeded: v >> 8))
    }
    mutating func i16(_ v: Int16) { u16(UInt16(bitPattern: v)) }
    mutating func u32(_ v: UInt32) {
        bytes.append(UInt8(truncatingIfNeeded: v))
        bytes.append(UInt8(truncatingIfNeeded: v >> 8))
        bytes.append(UInt8(truncatingIfNeeded: v >> 16))
        bytes.append(UInt8(truncatingIfNeeded: v >> 24))
    }
    mutating func i32(_ v: Int32) { u32(UInt32(bitPattern: v)) }
    mutating func f32(_ v: Float) { u32(v.bitPattern) }
    mutating func raw<S: Sequence>(_ s: S) where S.Element == UInt8 { bytes.append(contentsOf: s) }

    /// `s.encode("utf-8")[:16].ljust(16, b"\0")`
    mutating func name16(_ s: String) {
        let utf8 = Array(s.utf8.prefix(16))
        bytes.append(contentsOf: utf8)
        bytes.append(contentsOf: repeatElement(UInt8(0), count: 16 - utf8.count))
    }
}

struct ByteReader {
    private let bytes: [UInt8]
    private(set) var offset = 0

    init(_ bytes: [UInt8]) { self.bytes = bytes }

    var remaining: Int { bytes.count - offset }

    mutating func u8() throws -> UInt8 {
        guard remaining >= 1 else { throw FWP1.CodecError.badPayload("truncated") }
        defer { offset += 1 }
        return bytes[offset]
    }
    mutating func u16() throws -> UInt16 {
        let lo = try u8(), hi = try u8()
        return UInt16(lo) | (UInt16(hi) << 8)
    }
    mutating func i16() throws -> Int16 { Int16(bitPattern: try u16()) }
    mutating func u32() throws -> UInt32 {
        let b0 = try u8(), b1 = try u8(), b2 = try u8(), b3 = try u8()
        return UInt32(b0) | (UInt32(b1) << 8) | (UInt32(b2) << 16) | (UInt32(b3) << 24)
    }
    mutating func i32() throws -> Int32 { Int32(bitPattern: try u32()) }
    mutating func f32() throws -> Float { Float(bitPattern: try u32()) }
    mutating func take(_ n: Int) throws -> [UInt8] {
        guard n >= 0, remaining >= n else { throw FWP1.CodecError.badPayload("truncated") }
        defer { offset += n }
        return Array(bytes[offset..<(offset + n)])
    }
    mutating func rest() -> [UInt8] {
        defer { offset = bytes.count }
        return Array(bytes[offset...])
    }
    /// `b.split(b"\0", 1)[0].decode("utf-8", "replace")`
    mutating func name16() throws -> String {
        let raw = try take(16)
        let end = raw.firstIndex(of: 0) ?? raw.endIndex
        return String(decoding: raw[..<end], as: UTF8.self)
    }
}
