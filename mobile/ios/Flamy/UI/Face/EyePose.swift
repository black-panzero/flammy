import Foundation

/// One eye's shape, as a vector so springs can animate every parameter at once.
/// Units are relative to the base eye size (1 = neutral).
struct EyePose: Equatable {
    var v = SIMD16<Double>(repeating: 0)

    var width: Double { get { v[0] } set { v[0] = newValue } }
    var height: Double { get { v[1] } set { v[1] = newValue } }
    /// Corner radius as a fraction of the shorter side / 2.
    var corner: Double { get { v[2] } set { v[2] = newValue } }
    /// 0…1 of the eye covered from the top.
    var upperLid: Double { get { v[3] } set { v[3] = newValue } }
    /// Lid slope, radians. + = inner corner lower (stern), − = inner corner higher (worried).
    var lidTilt: Double { get { v[4] } set { v[4] = newValue } }
    /// 0…1 "smile" crescent pushing up from below.
    var lowerLid: Double { get { v[5] } set { v[5] = newValue } }
    var dx: Double { get { v[6] } set { v[6] = newValue } }
    var dy: Double { get { v[7] } set { v[7] = newValue } }
    /// Morph weights for the special shapes.
    var heart: Double { get { v[8] } set { v[8] = newValue } }
    var spiral: Double { get { v[9] } set { v[9] = newValue } }

    init(v: SIMD16<Double>) { self.v = v }

    init(width: Double = 1, height: Double = 1, corner: Double = 0.44, upperLid: Double = 0, lidTilt: Double = 0,
         lowerLid: Double = 0, dx: Double = 0, dy: Double = 0, heart: Double = 0, spiral: Double = 0) {
        self.width = width; self.height = height; self.corner = corner; self.upperLid = upperLid
        self.lidTilt = lidTilt; self.lowerLid = lowerLid; self.dx = dx; self.dy = dy
        self.heart = heart; self.spiral = spiral
    }
}

/// Both eyes plus face-level extras.
struct FacePose: Equatable {
    var left: EyePose
    var right: EyePose
    /// Listening ring visibility 0…1.
    var ring: Double = 0
    /// Where the emote wants the eyes to look when there's no one to look at (−1…1).
    var restingGaze = SIMD2<Double>(0, 0)

    static func target(for emote: Emote) -> FacePose {
        switch emote {
        case .neutral:
            FacePose(left: EyePose(), right: EyePose())
        case .happy:
            FacePose(left: EyePose(width: 1.06, height: 0.96, lowerLid: 0.52, dy: -0.03),
                     right: EyePose(width: 1.06, height: 0.96, lowerLid: 0.52, dy: -0.03))
        case .curious:
            FacePose(left: EyePose(width: 1.04, height: 1.1, dy: -0.02),
                     right: EyePose(width: 0.96, height: 0.84, upperLid: 0.16, lidTilt: -0.12),
                     restingGaze: SIMD2(0.25, 0.1))
        case .focused:
            FacePose(left: EyePose(width: 1.05, height: 0.66, corner: 0.38, upperLid: 0.14, lidTilt: 0.24),
                     right: EyePose(width: 1.05, height: 0.66, corner: 0.38, upperLid: 0.14, lidTilt: 0.24))
        case .surprised:
            FacePose(left: EyePose(width: 1.12, height: 1.26, corner: 0.5, dy: -0.04),
                     right: EyePose(width: 1.12, height: 1.26, corner: 0.5, dy: -0.04))
        case .sleepy:
            FacePose(left: EyePose(height: 0.86, upperLid: 0.6, lidTilt: -0.05, dy: 0.06),
                     right: EyePose(height: 0.86, upperLid: 0.6, lidTilt: -0.05, dy: 0.06),
                     restingGaze: SIMD2(0, -0.3))
        case .sad:
            FacePose(left: EyePose(height: 0.92, upperLid: 0.3, lidTilt: -0.34, dy: 0.07),
                     right: EyePose(height: 0.92, upperLid: 0.3, lidTilt: -0.34, dy: 0.07),
                     restingGaze: SIMD2(0, -0.35))
        case .love:
            FacePose(left: EyePose(width: 1.1, height: 1.1, heart: 1), right: EyePose(width: 1.1, height: 1.1, heart: 1))
        case .dizzy:
            FacePose(left: EyePose(width: 1.05, height: 1.05, spiral: 1), right: EyePose(width: 1.05, height: 1.05, spiral: 1))
        case .listening:
            FacePose(left: EyePose(width: 1.03, height: 1.06), right: EyePose(width: 1.03, height: 1.06), ring: 1)
        case .thinking:
            FacePose(left: EyePose(height: 0.9, upperLid: 0.12, lidTilt: 0.06),
                     right: EyePose(width: 0.94, height: 0.82, upperLid: 0.18, lidTilt: 0.06),
                     restingGaze: SIMD2(-0.45, 0.45))
        }
    }
}

/// A critically-tuned spring over a SIMD vector (response = seconds to mostly arrive).
struct VectorSpring<V: SIMD> where V.Scalar == Double {
    var value: V
    var velocity: V = .zero
    var response: Double
    var damping: Double

    mutating func step(toward target: V, dt: Double) {
        let k = pow(2 * .pi / response, 2)
        let c = 4 * .pi * damping / response
        var remaining = dt
        while remaining > 0 {
            let h = min(remaining, 1.0 / 240)
            let accel = (target - value) * k - velocity * c
            velocity += accel * h
            value += velocity * h
            remaining -= h
        }
    }
}
