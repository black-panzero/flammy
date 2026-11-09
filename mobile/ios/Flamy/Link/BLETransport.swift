import CoreBluetooth
import Foundation

/// CoreBluetooth central for the FWP1 Nordic-UART-style service.
///
/// The central manager runs on the main queue, so every delegate callback arrives on the main
/// thread; the `@preconcurrency` conformances let those callbacks be main-actor isolated and
/// trap loudly (instead of racing) if that assumption is ever broken.
@MainActor
final class BLETransport: NSObject, RobotTransport {
    static let serviceUUID = CBUUID(string: "6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
    static let rxUUID = CBUUID(string: "6E400002-B5A3-F393-E0A9-E50E24DCCA9E") // client → robot, write w/o response
    static let txUUID = CBUUID(string: "6E400003-B5A3-F393-E0A9-E50E24DCCA9E") // robot → client, notify

    let kind = TransportKind.bluetooth
    var onFrame: (@MainActor ([UInt8]) -> Void)?
    var onStatus: (@MainActor (LinkStatus) -> Void)?
    var onDiscovered: (@MainActor ([DiscoveredRobot]) -> Void)?
    var onRSSI: (@MainActor (Int) -> Void)?
    var onPaired: (@MainActor (UUID, String) -> Void)?

    /// The robot to connect to (remembered across launches). `nil` = scan only, for pairing.
    var preferredID: UUID?
    private(set) var maxWriteLength = 20

    private var central: CBCentralManager?
    private var peripheral: CBPeripheral?
    private var rxCharacteristic: CBCharacteristic?
    private var candidates: [UUID: CBPeripheral] = [:]
    private var discovered: [UUID: DiscoveredRobot] = [:]
    private var running = false
    private var pending: [[UInt8]] = []
    private var rssiTask: Task<Void, Never>?

    init(preferredID: UUID?) {
        self.preferredID = preferredID
        super.init()
    }

    // MARK: RobotTransport

    func start() {
        running = true
        if central == nil {
            central = CBCentralManager(delegate: self, queue: .main,
                                       options: [CBCentralManagerOptionShowPowerAlertKey: true])
        } else {
            evaluate()
        }
    }

    func stop() {
        running = false
        rssiTask?.cancel()
        rssiTask = nil
        central?.stopScan()
        if let peripheral { central?.cancelPeripheralConnection(peripheral) }
        peripheral = nil
        rxCharacteristic = nil
        pending.removeAll()
        onStatus?(.idle)
    }

    func send(_ frame: [UInt8], urgent: Bool) {
        guard let peripheral, let rx = rxCharacteristic, peripheral.state == .connected else { return }
        if urgent || peripheral.canSendWriteWithoutResponse {
            peripheral.writeValue(Data(frame), for: rx, type: .withoutResponse)
        } else {
            // Radio is busy: keep a short queue; stale drive frames are worthless.
            pending.append(frame)
            if pending.count > 4 { pending.removeFirst(pending.count - 4) }
        }
    }

    // MARK: Pairing

    /// Scan for every advertising Flamy without auto-connecting (pairing screen).
    func scanForPairing() {
        preferredID = nil
        discovered.removeAll()
        candidates.removeAll()
        if let peripheral { central?.cancelPeripheralConnection(peripheral) }
        peripheral = nil
        start()
    }

    func pair(with id: UUID) {
        preferredID = id
        guard let central, let candidate = candidates[id] else { return }
        central.stopScan()
        connect(candidate)
    }

    // MARK: Private

    private func evaluate() {
        guard running, let central else { return }
        switch central.state {
        case .poweredOn: break
        case .poweredOff: onStatus?(.unavailable("Bluetooth is off")); return
        case .unauthorized: onStatus?(.unavailable("Bluetooth permission needed")); return
        case .unsupported: onStatus?(.unavailable("Bluetooth isn't available on this device")); return
        case .resetting, .unknown: return
        @unknown default: return
        }
        if peripheral?.state == .connected || peripheral?.state == .connecting { return }

        if let id = preferredID {
            if let known = central.retrievePeripherals(withIdentifiers: [id]).first {
                connect(known)          // pending connects never time out on iOS: ideal for docking
                return
            }
            if let attached = central.retrieveConnectedPeripherals(withServices: [Self.serviceUUID])
                .first(where: { $0.identifier == id }) {
                connect(attached)
                return
            }
        }
        onStatus?(.scanning)
        central.scanForPeripherals(withServices: [Self.serviceUUID],
                                   options: [CBCentralManagerScanOptionAllowDuplicatesKey: true])
    }

    private func connect(_ target: CBPeripheral) {
        guard let central else { return }
        peripheral = target
        target.delegate = self
        onStatus?(.connecting(displayName(target)))
        central.connect(target, options: nil)
    }

    private func displayName(_ p: CBPeripheral) -> String {
        discovered[p.identifier]?.name ?? p.name ?? "Flamy"
    }

    private func flushPending() {
        guard let peripheral, let rx = rxCharacteristic else { return }
        while !pending.isEmpty, peripheral.canSendWriteWithoutResponse {
            peripheral.writeValue(Data(pending.removeFirst()), for: rx, type: .withoutResponse)
        }
    }

    private func startRSSI() {
        rssiTask?.cancel()
        rssiTask = Task { [weak self] in
            while !Task.isCancelled {
                self?.peripheral?.readRSSI()
                try? await Task.sleep(for: .seconds(2))
            }
        }
    }
}

extension BLETransport: @preconcurrency CBCentralManagerDelegate {
    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        evaluate()
    }

    func centralManager(_ central: CBCentralManager, didDiscover peripheral: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        let name = advertisementData[CBAdvertisementDataLocalNameKey] as? String ?? peripheral.name ?? "Flamy"
        let rssi = RSSI.intValue
        guard rssi != 127 else { return } // 127 = RSSI unavailable
        candidates[peripheral.identifier] = peripheral
        discovered[peripheral.identifier] = DiscoveredRobot(id: peripheral.identifier, name: name, rssi: rssi, lastSeen: .now)
        onDiscovered?(discovered.values.sorted { $0.rssi > $1.rssi })
        if let id = preferredID, id == peripheral.identifier {
            central.stopScan()
            connect(peripheral)
        }
    }

    func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        peripheral.delegate = self
        peripheral.discoverServices([Self.serviceUUID])
    }

    func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
        Log.link.error("BLE connect failed: \(error?.localizedDescription ?? "unknown", privacy: .public)")
        guard running else { return }
        onStatus?(.reconnecting(displayName(peripheral)))
        central.connect(peripheral, options: nil)
    }

    func centralManager(_ central: CBCentralManager, didDisconnectPeripheral peripheral: CBPeripheral, error: Error?) {
        rxCharacteristic = nil
        rssiTask?.cancel()
        guard running, peripheral.identifier == self.peripheral?.identifier else { return }
        onStatus?(.reconnecting(displayName(peripheral)))
        central.connect(peripheral, options: nil)   // auto-reconnect when it comes back into range
    }
}

extension BLETransport: @preconcurrency CBPeripheralDelegate {
    func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        guard let service = peripheral.services?.first(where: { $0.uuid == Self.serviceUUID }) else {
            Log.link.error("FWP1 service missing")
            return
        }
        peripheral.discoverCharacteristics([Self.rxUUID, Self.txUUID], for: service)
    }

    func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        for characteristic in service.characteristics ?? [] {
            if characteristic.uuid == Self.rxUUID { rxCharacteristic = characteristic }
            if characteristic.uuid == Self.txUUID { peripheral.setNotifyValue(true, for: characteristic) }
        }
    }

    func peripheral(_ peripheral: CBPeripheral, didUpdateNotificationStateFor characteristic: CBCharacteristic, error: Error?) {
        guard characteristic.uuid == Self.txUUID, characteristic.isNotifying, rxCharacteristic != nil else { return }
        // iOS negotiates the ATT MTU itself (an app cannot request one); read what we got.
        maxWriteLength = peripheral.maximumWriteValueLength(for: .withoutResponse)
        if maxWriteLength < 64 {
            Log.link.warning("Small BLE MTU (\(self.maxWriteLength)); large frames may be truncated")
        }
        let name = displayName(peripheral)
        onStatus?(.connected(name))
        onPaired?(peripheral.identifier, name)
        startRSSI()
    }

    func peripheral(_ peripheral: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
        guard error == nil, characteristic.uuid == Self.txUUID, let value = characteristic.value else { return }
        onFrame?([UInt8](value))
    }

    func peripheral(_ peripheral: CBPeripheral, didReadRSSI RSSI: NSNumber, error: Error?) {
        if error == nil { onRSSI?(RSSI.intValue) }
    }

    func peripheralIsReady(toSendWriteWithoutResponse peripheral: CBPeripheral) {
        flushPending()
    }
}
