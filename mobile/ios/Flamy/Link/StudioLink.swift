import Foundation
import Observation
import UIKit

/// Optional JSON-over-WebSocket link to Perceptx Studio (`ws://<laptop>:8765/phone`,
/// protocol/STUDIO_API.md). The phone stays the robot owner; Studio drives *through* it.
@MainActor
@Observable
final class StudioLink {
    enum Status: Equatable {
        case off, connecting, connected, failed(String)
        var label: String {
            switch self {
            case .off: "Off"
            case .connecting: "Connecting…"
            case .connected: "Connected"
            case .failed(let why): why
            }
        }
    }

    private(set) var status: Status = .off
    private(set) var host = ""

    /// Server → phone commands (drive, estop, arm, mode, param_set, param_save, mission, say, place).
    @ObservationIgnored var onCommand: (@MainActor ([String: Any]) -> Void)?
    @ObservationIgnored var onConnected: (@MainActor () -> Void)?

    @ObservationIgnored private var socket: URLSessionWebSocketTask?
    @ObservationIgnored private var receiveTask: Task<Void, Never>?
    @ObservationIgnored private var retryTask: Task<Void, Never>?
    @ObservationIgnored private var attempt = 0
    @ObservationIgnored private var wanted = false
    @ObservationIgnored private var sendsInFlight = 0

    var isConnected: Bool { status == .connected }

    func connect(host: String) {
        let trimmed = host.trimmingCharacters(in: .whitespaces)
        guard !trimmed.isEmpty, let url = URL(string: "ws://\(trimmed):8765/phone") else {
            status = .failed("Enter the laptop's IP address")
            return
        }
        self.host = trimmed
        wanted = true
        open(url)
    }

    func disconnect() {
        wanted = false
        retryTask?.cancel()
        closeSocket()
        status = .off
    }

    /// Fire-and-forget JSON message. Frames are skipped while a send is backed up.
    func send(_ message: [String: Any], droppable: Bool = false) {
        guard let socket, status == .connected || message.string("type") == "hello" else { return }
        if droppable, sendsInFlight > 2 { return }
        guard let text = JSON.string(message) else { return }
        sendsInFlight += 1
        Task { [weak self] in
            do {
                try await socket.send(.string(text))
            } catch {
                self?.fail("Studio connection dropped")
            }
            self?.sendsInFlight -= 1
        }
    }

    // MARK: Private

    private func open(_ url: URL) {
        closeSocket()
        status = .connecting
        let socket = URLSession.shared.webSocketTask(with: url)
        socket.maximumMessageSize = 4 * 1024 * 1024
        self.socket = socket
        socket.resume()

        let hello: [String: Any] = [
            "type": "hello", "name": UIDevice.current.name, "model": "iPhone",
            "app_version": Bundle.main.object(forInfoDictionaryKey: "CFBundleShortVersionString") as? String ?? "0",
        ]
        guard let text = JSON.string(hello) else { return }
        receiveTask = Task { [weak self] in
            do {
                try await socket.send(.string(text))
                self?.didOpen()
                while !Task.isCancelled {
                    let message = try await socket.receive()
                    self?.handle(message)
                }
            } catch {
                guard !Task.isCancelled else { return }
                self?.fail("Can't reach Studio at \(url.host ?? "")")
            }
        }
    }

    private func didOpen() {
        attempt = 0
        status = .connected
        onConnected?()
    }

    private func handle(_ message: URLSessionWebSocketTask.Message) {
        let data: Data? = switch message {
        case .string(let text): text.data(using: .utf8)
        case .data(let data): data
        @unknown default: nil
        }
        guard let data, let json = JSON.object(data) else { return }
        onCommand?(json)
    }

    private func fail(_ reason: String) {
        closeSocket()
        status = .failed(reason)
        guard wanted, let url = URL(string: "ws://\(host):8765/phone") else { return }
        attempt += 1
        let delay = min(10, 1 << min(attempt, 4))
        retryTask?.cancel()
        retryTask = Task { [weak self] in
            try? await Task.sleep(for: .seconds(delay))
            guard !Task.isCancelled else { return }
            self?.open(url)
        }
    }

    private func closeSocket() {
        receiveTask?.cancel()
        receiveTask = nil
        socket?.cancel(with: .goingAway, reason: nil)
        socket = nil
        sendsInFlight = 0
    }
}
