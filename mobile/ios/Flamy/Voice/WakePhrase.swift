import Foundation

/// "Hey Flamy" spotting on partial transcripts. The recogniser hears an unusual name in many
/// ways, so we accept the common mishearings and return where the command begins.
enum WakePhrase {
    static let variants = [
        "hey flamy", "hey flamey", "hey flamie", "hey flame me", "hey fla me", "hey flaming",
        "hey flemmy", "hey framy", "hey famy", "hey fame me", "a flamy", "hay flamy", "hi flamy",
        "ok flamy", "okay flamy",
    ]

    /// Range of the earliest wake phrase in `text`, if any.
    static func match(in text: String) -> Range<String.Index>? {
        variants
            .compactMap { text.range(of: $0, options: [.caseInsensitive, .diacriticInsensitive]) }
            .min { $0.lowerBound < $1.lowerBound }
    }
}
