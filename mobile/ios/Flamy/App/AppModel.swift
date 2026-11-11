import Foundation
import Observation
import UIKit

/// The composition root: owns every subsystem and wires their callbacks together.
@MainActor
@Observable
final class AppModel {
    let settings: Settings
    let robot: RobotState
    let link: RobotLink
    let perception: Perception
    let localization: Localization
    let places: Places
    let arbiter: Arbiter
    let face: FaceModel
    let missions: MissionRunner
    let voice: FlamyVoice
    let listener: SpeechListener
    let planner: Planner
    let brain: Brain
    let studio: StudioLink

    @ObservationIgnored private var studioLoop: Task<Void, Never>?
    @ObservationIgnored private var started = false

    init() {
        let settings = Settings()
        let robot = RobotState()
        let perception = Perception()
        let face = FaceModel()
        let missions = MissionRunner()
        let link = RobotLink(state: robot)
        let localization = Localization()
        let places = Places()
        let arbiter = Arbiter(robot: robot, perception: perception)
        let voice = FlamyVoice()
        let listener = SpeechListener()
        let planner = Planner(settings: settings)
        self.settings = settings
        self.robot = robot
        self.link = link
        self.perception = perception
        self.localization = localization
        self.places = places
        self.arbiter = arbiter
        self.face = face
        self.missions = missions
        self.voice = voice
        self.listener = listener
        self.planner = planner
        self.studio = StudioLink()
        self.brain = Brain(face: face, missions: missions, robot: robot, link: link, arbiter: arbiter,
                           perception: perception, localization: localization, places: places,
                           voice: voice, listener: listener, planner: planner)
        wire()
    }

    // MARK: Lifecycle

    func start() {
        guard !started else { return }
        started = true
        Haptics.prepare()
        perception.mount = settings.mountOrientation
        if settings.perceptionEnabled { perception.start(worldMap: places.savedWorldMap) }
        connectRobot()
        brain.start()
        listener.wakeWordEnabled = settings.wakePhraseEnabled
        if settings.studioEnabled { studio.connect(host: settings.studioHost) }
        startStudioLoop()
    }

    func connectRobot() {
        link.use(settings.transport, studioHost: settings.studioHost, preferredPeripheral: settings.lastPeripheralID)
    }

    func setTransport(_ kind: TransportKind) {
        settings.transport = kind
        connectRobot()
    }

    func setPerception(_ on: Bool) {
        settings.perceptionEnabled = on
        on ? perception.start(worldMap: places.savedWorldMap) : perception.stop()
    }

    func setStudio(_ on: Bool) {
        settings.studioEnabled = on
        on ? studio.connect(host: settings.studioHost) : studio.disconnect()
        perception.setStreamsToStudio(on && studio.isConnected)
    }

    func setWakePhrase(_ on: Bool) {
        settings.wakePhraseEnabled = on
        listener.wakeWordEnabled = on
    }

    func setMount(_ mount: MountOrientation) {
        settings.mountOrientation = mount
        perception.mount = mount
    }

    /// Keep the screen awake while docked on a robot.
    func updateIdleTimer() {
        UIApplication.shared.isIdleTimerDisabled = link.isConnected && link.transportKind != .simulated
    }

    // MARK: Wiring

    private func wire() {
        link.commandProvider = { [weak self] in self?.arbiter.resolve() }
        link.onEstop = { [weak self] in
            self?.brain.stopEverything(reason: "Emergency stop")
            Haptics.stop()
        }
        link.onPaired = { [weak self] id in
            self?.settings.lastPeripheralID = id
        }
        link.onMessage = { [weak self] message in
            guard let self else { return }
            switch message {
            case .state:
                self.localization.update(odometry: self.robot.odometry)
            case .info(let info):
                self.studio.send(["type": "info", "proto": info.proto, "board": info.boardName, "motor": info.motorName,
                                  "caps": info.caps, "fw": info.firmware, "name": info.name])
            case .param(let id, let value):
                self.studio.send(["type": "param", "id": id, "name": ParamSpec.byID[id]?.name ?? "p\(id)", "value": value])
            case .log(let level, let text):
                self.studio.send(["type": "log", "level": level, "text": text, "source": "robot", "t": Date().timeIntervalSince1970])
            case .imu(let m):   // STUDIO_API.md `imu` (same fields as protocol.to_dict)
                self.studio.send(["type": "imu", "t_ms": m.tMs, "ax": m.ax, "ay": m.ay, "az": m.az, "gx": m.gx, "gy": m.gy,
                                  "gz": m.gz, "pitch": m.pitch, "roll": m.roll, "accel_trust": m.accelTrust])
            case .actuators(let a):
                var msg: [String: Any] = ["type": "actuators", "t_ms": a.tMs, "thrust_l": a.thrustL, "thrust_r": a.thrustR,
                                          "duty_l": a.dutyL, "duty_r": a.dutyR, "stand_deg": a.standDeg,
                                          "stand_cmd_deg": a.standCmdDeg, "phase": a.phase, "phase_name": a.phaseName,
                                          "skill_id": a.skillID, "skill": a.skillName, "skill_t_ms": a.skillTMs]
                if let f = a.frontStandDeg { msg["front_stand_deg"] = f }          // front kickstand fitted
                if let f = a.frontStandCmdDeg { msg["front_stand_cmd_deg"] = f }
                self.studio.send(msg)
            default: break
            }
        }

        perception.onVIO = { [weak self] sample in self?.localization.update(vio: sample) }
        perception.onAnchors = { [weak self] updates in self?.places.apply(updates) }
        perception.onStudioFrame = { [weak self] jpeg, w, h in
            guard let self else { return }
            let detections = self.perception.vision.detections.map { d -> [String: Any] in
                ["label": d.kind.rawValue, "conf": d.confidence,
                 "box": [d.box.minX, d.box.minY, d.box.width, d.box.height].map { Double($0) }]
            }
            self.studio.send(["type": "phone_frame", "jpeg_b64": jpeg.base64EncodedString(), "w": w, "h": h,
                              "t": Date().timeIntervalSince1970, "detections": detections], droppable: true)
        }

        missions.attach(brain.makeSkillContext())
        missions.onUpdate = { [weak self] mission in self?.studio.send(mission.studioPayload()) }

        voice.onSpeakingChanged = { [weak self] speaking in self?.listener.setFlamySpeaking(speaking) }
        listener.onWake = { [weak self] in self?.brain.didWake() }
        listener.onUtterance = { [weak self] text in
            self?.brain.listeningEnded()
            self?.brain.hear(text)
        }
        listener.onPartial = { [weak self] text in self?.studio.send(["type": "speech", "role": "user", "text": text, "final": false]) }

        brain.onSpeech = { [weak self] role, text, final in
            self?.studio.send(["type": "speech", "role": role.rawValue, "text": text, "final": final])
        }
        brain.onEmote = { [weak self] emote in self?.studio.send(["type": "emote", "name": emote.rawValue]) }

        studio.onConnected = { [weak self] in
            guard let self else { return }
            self.studio.send(self.places.studioPayload())
            self.perception.setStreamsToStudio(true)
        }
        studio.onCommand = { [weak self] command in self?.handleStudio(command) }
    }

    // MARK: Studio

    private func handleStudio(_ c: [String: Any]) {
        switch c.string("type") {
        case "drive":
            arbiter.setStudio(DriveCommand(v: c.double("v") ?? 0, w: c.double("w") ?? 0))
        case "estop":
            brain.emergencyStop()
        case "arm":
            link.arm(c.bool("on") ?? false)
        case "mode":
            let modes: [String: FWP1.Mode] = ["idle": .idle, "balance": .balance, "wheels_test": .wheelsTest, "calibrate_imu": .calibrateIMU]
            if let mode = c.string("mode").flatMap({ modes[$0] }) { link.setMode(mode) }
        case "param_set":
            let id = (c.double("id").map { UInt8(clamping: Int($0)) }) ?? c.string("name").flatMap { ParamSpec.byName[$0]?.id }
            if let id, let value = c.double("value") { link.setParam(id, Float(value)) }
        case "param_save":
            link.saveParams()
        case "stand":   // STUDIO_API.md: mode stow/deploy/auto, angle_deg = rest angle from the ground, which rear/front/both
            let modes: [String: FWP1.StandMode] = ["stow": .stow, "deploy": .deploy, "auto": .auto]
            let which = FWP1.StandWhich.allCases.first { $0.wireName == c.string("which") } ?? .rear
            if let mode = c.string("mode").flatMap({ modes[$0] }) {
                _ = link.sendMessage(.standCommand(mode, restDeg: c.double("angle_deg") ?? 0, which: which))
            }
        case "skill":   // skill name, action start/stop, arg in deg (turns) or m (drive_straight)
            let ids = FWP1.skillNames.filter { $0.value != "none" && $0.value != "catch" }
            if let name = c.string("skill"), let id = ids.first(where: { $0.value == name })?.key {
                let arg = c.double("arg") ?? 0
                let wire = name == "drive_straight" ? arg * 1000 : (name.hasPrefix("turn") || name == "spin_in_place" ? arg * 100 : arg)
                _ = link.sendMessage(.skillCommand(id: id, start: c.string("action") != "stop", arg: wire))
            }
        case "mission":
            if c.string("action") == "abort" { brain.stopEverything(reason: "Stopped from Studio") }
            else if let text = c.string("text") { brain.hear(text) }
        case "say":
            if let text = c.string("text") { Task { await brain.say(text) } }
        case "place":
            handleStudioPlace(c)
        default:
            break
        }
    }

    private func handleStudioPlace(_ c: [String: Any]) {
        guard let name = c.string("name") else { return }
        switch c.string("action") {
        case "add":
            if let x = c.double("x"), let y = c.double("y") {
                places.addFromStudio(name: name, pose: Pose2D(x: x, y: y, yaw: c.double("yaw") ?? 0))
            } else {
                Task { await places.save(name: name, localization: localization, perception: perception) }
            }
        case "rename":
            if let place = places.find(name), let newName = c.string("new_name") { places.rename(place, to: newName) }
        case "delete":
            if let place = places.find(name) { places.delete(place, perception: perception) }
        default: break
        }
        studio.send(places.studioPayload())
    }

    /// State relay 10 Hz, pose 10 Hz, phone status 1 Hz.
    private func startStudioLoop() {
        studioLoop = Task { [weak self] in
            var tick = 0
            while !Task.isCancelled {
                try? await Task.sleep(for: .milliseconds(100))
                guard let self else { return }
                self.updateIdleTimer()
                guard self.studio.isConnected else { continue }
                tick += 1
                if self.robot.isFresh { self.studio.send(self.robot.studioDictionary(), droppable: true) }
                if let vio = self.perception.lastVIO {
                    self.studio.send(["type": "phone_pose", "x": Double(vio.position.x), "y": Double(vio.position.y),
                                      "z": Double(vio.position.z), "yaw": vio.pose.yaw,
                                      "tracking": vio.tracking.rawValue], droppable: true)
                }
                if tick % 10 == 0 { self.studio.send(self.phoneStatus()) }
            }
        }
    }

    private func phoneStatus() -> [String: Any] {
        UIDevice.current.isBatteryMonitoringEnabled = true
        let thermal = switch ProcessInfo.processInfo.thermalState {
        case .nominal: "nominal"
        case .fair: "fair"
        case .serious: "serious"
        case .critical: "critical"
        @unknown default: "unknown"
        }
        return ["type": "phone", "connected": true, "name": UIDevice.current.name,
                "battery": Double(UIDevice.current.batteryLevel), "thermal": thermal,
                "brain_state": brain.state.rawValue]
    }
}
