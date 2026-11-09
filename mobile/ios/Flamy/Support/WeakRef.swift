import Foundation

/// A `Sendable` weak reference to a main-actor object, for `@Sendable` callbacks that hop back
/// to the main actor. Capturing `let ref = WeakRef(self)` avoids re-capturing a `weak var self`
/// inside nested concurrent closures (a Swift 6 diagnostic).
struct WeakRef<Object: AnyObject & Sendable>: Sendable {
    weak var object: Object?
    init(_ object: Object) { self.object = object }
}
