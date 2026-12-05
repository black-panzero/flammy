import Foundation

/// The firmware parameter table (protocol/PROTOCOL.md § Parameters).
struct ParamSpec: Sendable, Identifiable, Hashable {
    enum Group: String, Sendable, CaseIterable {
        case balance = "Balance"
        case speed = "Speed loop"
        case turning = "Turning"
        case limits = "Limits & safety"
        case hardware = "Hardware"
        case dcMotor = "DC motors"
        case stand = "Kickstand"
        case neck = "Neck"
    }

    let id: UInt8
    let name: String
    let defaultValue: Float
    let min: Float
    let max: Float
    let unit: String
    let group: Group

    /// Integer-valued params (counts, flags, ms, Hz) get a stepped slider.
    var isInteger: Bool {
        [11, 12, 13, 15, 16, 17, 19, 20, 21, 22, 23].contains(id)
    }

    var isFlag: Bool { id == 21 || id == 22 }

    /// Human label for the tuning UI ("kp_pitch" → "Kp pitch").
    var label: String {
        let words = name.split(separator: "_").map(String.init)
        guard let first = words.first else { return name }
        return ([first.prefix(1).uppercased() + first.dropFirst()] + words.dropFirst()).joined(separator: " ")
    }

    static let all: [ParamSpec] = [
        .init(id: 1, name: "kp_pitch", defaultValue: 1.4066, min: 0, max: 5, unit: "(m/s²)/°", group: .balance),
        .init(id: 2, name: "ki_pitch", defaultValue: 0.0, min: 0, max: 5, unit: "", group: .balance),
        .init(id: 3, name: "kd_pitch", defaultValue: 0.0558, min: 0, max: 1, unit: "per °/s", group: .balance),
        .init(id: 4, name: "kp_speed", defaultValue: 0.0183, min: 0, max: 1, unit: "° per mm/s", group: .speed),
        .init(id: 5, name: "ki_speed", defaultValue: 0.0014, min: 0, max: 1, unit: "", group: .speed),
        .init(id: 6, name: "k_yaw", defaultValue: 1.0, min: 0, max: 5, unit: "", group: .turning),
        .init(id: 7, name: "kp_yaw", defaultValue: 0.19, min: 0, max: 1, unit: "", group: .turning),
        .init(id: 8, name: "pitch_trim_deg", defaultValue: 0.0, min: -10, max: 10, unit: "°", group: .balance),
        .init(id: 9, name: "max_tilt_deg", defaultValue: 8.0, min: 1, max: 20, unit: "°", group: .limits),
        .init(id: 10, name: "fall_angle_deg", defaultValue: 40.0, min: 15, max: 180, unit: "°", group: .limits),
        .init(id: 11, name: "max_speed_mm_s", defaultValue: 900, min: 50, max: 2000, unit: "mm/s", group: .limits),
        .init(id: 12, name: "max_accel_mm_s2", defaultValue: 1500, min: 100, max: 10000, unit: "mm/s²", group: .limits),
        .init(id: 13, name: "cmd_timeout_ms", defaultValue: 500, min: 100, max: 5000, unit: "ms", group: .limits),
        .init(id: 14, name: "comp_alpha", defaultValue: 0.9938, min: 0.5, max: 0.999, unit: "", group: .balance),
        .init(id: 15, name: "wheel_diameter_mm", defaultValue: 90, min: 30, max: 300, unit: "mm", group: .hardware),
        .init(id: 16, name: "track_mm", defaultValue: 176, min: 50, max: 500, unit: "mm", group: .hardware),
        .init(id: 17, name: "steps_per_rev", defaultValue: 3200, min: 200, max: 51200, unit: "", group: .hardware),
        .init(id: 18, name: "vbat_scale", defaultValue: 4.03, min: 1, max: 20, unit: "×", group: .hardware),
        .init(id: 19, name: "vbat_low_mv", defaultValue: 10500, min: 3000, max: 30000, unit: "mV", group: .limits),
        .init(id: 20, name: "telem_hz", defaultValue: 50, min: 5, max: 100, unit: "Hz", group: .hardware),
        .init(id: 21, name: "invert_left", defaultValue: 0, min: 0, max: 1, unit: "", group: .hardware),
        .init(id: 22, name: "invert_right", defaultValue: 1, min: 0, max: 1, unit: "", group: .hardware),
        .init(id: 23, name: "max_turn_mrad_s", defaultValue: 3000, min: 100, max: 10000, unit: "mrad/s", group: .limits),
        .init(id: 24, name: "kp_motor_dc", defaultValue: 0.8, min: 0, max: 10, unit: "", group: .dcMotor),
        .init(id: 25, name: "deadband_dc", defaultValue: 0.06, min: 0, max: 0.9, unit: "duty", group: .dcMotor),
        .init(id: 26, name: "stand_rest_deg", defaultValue: 45, min: 1, max: 60, unit: "deg", group: .stand),
        .init(id: 27, name: "stand_auto", defaultValue: 1, min: 0, max: 1, unit: "", group: .stand),
        .init(id: 28, name: "getup_enable", defaultValue: 1, min: 0, max: 1, unit: "", group: .stand),
        .init(id: 29, name: "stand_speed_dps", defaultValue: 120, min: 10, max: 600, unit: "deg/s", group: .stand),
        .init(id: 30, name: "getup_max_tries", defaultValue: 3, min: 1, max: 10, unit: "", group: .stand),
        .init(id: 31, name: "stand_trim_deg", defaultValue: 0, min: -20, max: 20, unit: "deg", group: .stand),
        .init(id: 32, name: "front_stand_enable", defaultValue: 1, min: 0, max: 1, unit: "", group: .stand),
        .init(id: 33, name: "front_rest_deg", defaultValue: 50, min: 30, max: 60, unit: "deg", group: .stand),
        .init(id: 34, name: "front_stand_trim_deg", defaultValue: 0, min: -20, max: 20, unit: "deg", group: .stand),
        .init(id: 35, name: "neck_pan_deg", defaultValue: 0, min: -90, max: 90, unit: "deg", group: .neck),
        .init(id: 36, name: "neck_tilt_deg", defaultValue: 0, min: -30, max: 60, unit: "deg", group: .neck),
        .init(id: 37, name: "neck_speed_dps", defaultValue: 180, min: 10, max: 600, unit: "deg/s", group: .neck),
        .init(id: 38, name: "bal_mode", defaultValue: 0, min: 0, max: 1, unit: "", group: .balance),
        .init(id: 39, name: "bal_kp", defaultValue: 0.08, min: 0, max: 1, unit: "duty/deg", group: .balance),
        .init(id: 40, name: "bal_ki", defaultValue: 0.5, min: 0, max: 5, unit: "duty/deg·s", group: .balance),
        .init(id: 41, name: "bal_kd", defaultValue: 0.0025, min: 0, max: 0.1, unit: "duty/(deg/s)", group: .balance),
        .init(id: 42, name: "imu_cal", defaultValue: 0, min: 0, max: 2, unit: "", group: .balance),
        .init(id: 43, name: "dc_pulse_band", defaultValue: 0, min: 0, max: 0.5, unit: "", group: .balance),
        .init(id: 44, name: "k_accel_lean", defaultValue: 0, min: 0, max: 0.1, unit: "° per mm/s²", group: .speed),
    ]

    static let byID: [UInt8: ParamSpec] = Dictionary(uniqueKeysWithValues: all.map { ($0.id, $0) })
    static let byName: [String: ParamSpec] = Dictionary(uniqueKeysWithValues: all.map { ($0.name, $0) })

    func clamp(_ v: Float) -> Float { Swift.min(max, Swift.max(min, v)) }
}
