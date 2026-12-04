"""PadLink: the game controller's USB / Bluetooth link, and what it says over time."""
import asyncio
import unittest

from perceptx_studio.pad_link import PadLink, parse_bt_info, parse_input_devices, is_pad

DS4_USB = """I: Bus=0003 Vendor=054c Product=09cc Version=8111
N: Name="Sony Interactive Entertainment Wireless Controller"
P: Phys=usb-0000:00:14.0-1/input3
S: Sysfs=/devices/pci0000:00/0000:00:14.0/usb1/1-1/1-1:1.3/0003:054C:09CC.0004/input/input21
U: Uniq=a6:63:e1:ea:5d:ea
H: Handlers=event15 js0
B: EV=20000b

I: Bus=0003 Vendor=054c Product=09cc Version=8111
N: Name="Sony Interactive Entertainment Wireless Controller Motion Sensors"
U: Uniq=a6:63:e1:ea:5d:ea
H: Handlers=event16

I: Bus=0011 Vendor=0001 Product=0001 Version=ab41
N: Name="AT Translated Set 2 keyboard"
H: Handlers=sysrq kbd event3 leds
"""
DS4_BT = DS4_USB.replace("Bus=0003", "Bus=0005")


class Clock:
    def __init__(self): self.t = 1000.0
    def __call__(self): return self.t


class FakeBt:
    available = True

    def __init__(self):
        self.connects, self.disconnects = [], []
        self.answers = True
        self.on_connect = None

    async def run(self, *a, **k): return ""
    async def powered(self): return True
    async def paired_pads(self): return [{"mac": "a6:63:e1:ea:5d:ea", "name": "Wireless Controller", "connected": False, "trusted": True}]

    async def connect(self, mac):
        self.connects.append(mac)
        if self.answers and self.on_connect:
            self.on_connect()
        return self.answers

    async def disconnect(self, mac): self.disconnects.append(mac)


def make(text=""):
    box = {"text": text}
    msgs, clock, bt = [], Clock(), FakeBt()
    link = PadLink(msgs.append, read_devices=lambda: parse_input_devices(box["text"]), bluetooth=bt,
                   battery=lambda mac: None, supported=True, clock=clock)
    return link, box, msgs, clock, bt


class ParseTest(unittest.TestCase):
    def test_only_the_joystick_entry_counts(self):
        devs = parse_input_devices(DS4_USB)
        self.assertEqual(len(devs), 1)
        d = devs[0]
        self.assertEqual((d["transport"], d["model"], d["mac"]), ("usb", "DualShock 4", "a6:63:e1:ea:5d:ea"))
        self.assertEqual(parse_input_devices(DS4_BT)[0]["transport"], "bluetooth")

    def test_bt_info(self):
        info = parse_bt_info("Device A6:63\n\tName: Wireless Controller\n\tIcon: input-gaming\n\tPaired: yes\n\tConnected: no\n")
        self.assertEqual(info, {"name": "Wireless Controller", "icon": "input-gaming", "paired": True, "connected": False})
        self.assertTrue(is_pad(info))
        self.assertFalse(is_pad({"name": "JBL Flip 5", "icon": "audio-card"}))


class StateTest(unittest.TestCase):
    def test_not_connected_yet_until_something_appears(self):
        link, box, msgs, clock, _ = make()
        link.tick()
        self.assertEqual(msgs[-1]["state"], "waiting")
        self.assertEqual(msgs[-1]["connections"], 0)
        box["text"] = DS4_USB
        clock.t += 5
        link.tick()
        m = msgs[-1]
        self.assertEqual((m["state"], m["transport"], m["name"]), ("connected", "usb", "DualShock 4"))
        self.assertEqual(m["since"], clock.t)

    def test_unplug_is_lost_with_reason_and_duration_then_comes_back(self):
        link, box, msgs, clock, _ = make(DS4_USB)
        link.tick()
        clock.t += 120
        box["text"] = ""
        link.tick()
        m = msgs[-1]
        self.assertEqual(m["state"], "lost")
        self.assertIn("USB cable unplugged", m["reason"])
        self.assertEqual(m["lost_after_s"], 120)
        self.assertEqual(m["transport"], "usb")
        box["text"] = DS4_USB
        link.tick()
        self.assertEqual((msgs[-1]["state"], msgs[-1]["connections"]), ("connected", 2))

    def test_bluetooth_drop_says_bluetooth(self):
        link, box, msgs, _, _ = make(DS4_BT)
        link.tick()
        box["text"] = ""
        link.tick()
        self.assertIn("Bluetooth link dropped", msgs[-1]["reason"])

    def test_usb_to_bluetooth_is_the_same_controller(self):
        link, box, msgs, _, _ = make(DS4_USB)
        link.tick()
        box["text"] = DS4_BT
        link.tick()
        self.assertEqual((msgs[-1]["state"], msgs[-1]["transport"]), ("connected", "bluetooth"))

    def test_listen_off_waits_for_connect(self):
        link, box, msgs, _, _ = make(DS4_USB)
        asyncio.run(link.request({"action": "listen", "on": False}))
        self.assertEqual(msgs[-1]["state"], "waiting")
        asyncio.run(link.request({"action": "connect", "transport": "usb"}))
        self.assertEqual(msgs[-1]["state"], "connected")

    def test_disconnect_holds_until_replugged_or_connect(self):
        link, box, msgs, _, _ = make(DS4_USB)
        link.tick()
        asyncio.run(link.request({"action": "disconnect"}))
        link.tick()
        self.assertEqual(msgs[-1]["state"], "disconnected")      # still plugged, still ignored
        box["text"] = ""
        link.tick()
        self.assertEqual(msgs[-1]["state"], "disconnected")      # unplugged after a disconnect: not "lost"
        box["text"] = DS4_USB
        link.tick()
        self.assertEqual(msgs[-1]["state"], "connected")         # re-plugged: picked up again

    def test_connect_usb_without_cable_reports_error(self):
        link, box, msgs, _, _ = make()
        asyncio.run(link.request({"action": "connect", "transport": "usb"}))
        self.assertEqual(msgs[-1]["state"], "waiting")
        self.assertIn("No controller on USB", msgs[-1]["error"])

    def test_connect_paired_bluetooth(self):
        link, box, msgs, _, bt = make()
        bt.on_connect = lambda: box.update(text=DS4_BT)
        asyncio.run(link.refresh_paired())
        asyncio.run(link.request({"action": "connect", "transport": "bluetooth", "mac": "A6:63:E1:EA:5D:EA"}))
        self.assertEqual(bt.connects, ["a6:63:e1:ea:5d:ea"])
        self.assertTrue(any(m["state"] == "connecting" for m in msgs))
        self.assertEqual((msgs[-1]["state"], msgs[-1]["transport"]), ("connected", "bluetooth"))
        asyncio.run(link.request({"action": "disconnect"}))
        self.assertEqual(bt.disconnects, ["a6:63:e1:ea:5d:ea"])
        self.assertEqual(msgs[-1]["state"], "disconnected")

    def test_bluetooth_no_answer_goes_back(self):
        import perceptx_studio.pad_link as pl
        old, pl.BT_APPEAR_TIMEOUT_S = pl.BT_APPEAR_TIMEOUT_S, 0.0
        try:
            link, box, msgs, _, bt = make()
            bt.answers = False
            asyncio.run(link.refresh_paired())
            asyncio.run(link.request({"action": "connect", "transport": "bluetooth"}))
            self.assertEqual(msgs[-1]["state"], "waiting")
            self.assertIn("did not answer", msgs[-1]["error"])
        finally:
            pl.BT_APPEAR_TIMEOUT_S = old

    def test_unsupported_platform(self):
        msgs = []
        link = PadLink(msgs.append, read_devices=lambda: [], bluetooth=FakeBt(), supported=False)
        asyncio.run(link.start())
        self.assertFalse(msgs[-1]["supported"])


if __name__ == "__main__":
    unittest.main()
