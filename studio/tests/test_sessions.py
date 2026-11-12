"""Sessions: the User-Agent parser, the network classes and the derived roles (no server needed)."""
import time
import unittest

from perceptx_studio.sessions import Session, network_of, parse_user_agent

UAS = {
    # Safari on an iPhone, and the same phone running the page installed on the Home Screen (no "Safari/")
    "Mozilla/5.0 (iPhone; CPU iPhone OS 17_5 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) "
    "Version/17.5 Mobile/15E148 Safari/604.1": ("iPhone", "Safari 17"),
    "Mozilla/5.0 (iPhone; CPU iPhone OS 17_5 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) "
    "Mobile/15E148": ("iPhone", "Home Screen app (iOS 17)"),
    "Mozilla/5.0 (iPhone; CPU iPhone OS 17_5 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) "
    "CriOS/141.0.7390.41 Mobile/15E148 Safari/604.1": ("iPhone", "Chrome 141"),
    "Mozilla/5.0 (iPad; CPU OS 16_6 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/16.6 "
    "Mobile/15E148 Safari/604.1": ("iPad", "Safari 16"),
    # Edge and Chrome both say Safari; Edge also says Chrome
    "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 "
    "Safari/537.36 Edg/141.0.0.0": ("Windows PC", "Edge 141"),
    "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 "
    "Safari/537.36": ("Windows PC", "Chrome 141"),
    "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/140.0.0.0 "
    "Safari/537.36": ("Linux PC", "Chrome 140"),
    "Mozilla/5.0 (X11; Ubuntu; Linux x86_64; rv:131.0) Gecko/20100101 Firefox/131.0": ("Linux PC", "Firefox 131"),
    "Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/605.1.15 (KHTML, like Gecko) Version/17.4 "
    "Safari/605.1.15": ("Mac", "Safari 17"),
    "Mozilla/5.0 (Linux; Android 14; Pixel 8) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 Mobile "
    "Safari/537.36": ("Android phone", "Chrome 141"),
    "Mozilla/5.0 (Linux; Android 13; SM-X700) AppleWebKit/537.36 (KHTML, like Gecko) SamsungBrowser/25.0 "
    "Chrome/121.0.0.0 Safari/537.36": ("Android tablet", "Samsung Internet 25"),
    "Python/3.10 websockets/15.0": ("Unknown device", "Script"),
    "Flamy/12 CFNetwork/1496.0.7 Darwin/23.5.0": ("Apple device", "App"),
    "": ("Unknown device", "Unknown"),
}


class SessionsTest(unittest.TestCase):
    def test_user_agents(self) -> None:
        for ua, want in UAS.items():
            self.assertEqual(parse_user_agent(ua), want, ua)
        self.assertEqual(parse_user_agent(None), ("Unknown device", "Unknown"))
        self.assertEqual(parse_user_agent("x" * 5000)[0], "Unknown device")      # junk does not raise

    def test_networks(self) -> None:
        own = ["192.168.1.20", "100.90.1.1"]
        for addr, want in {"127.0.0.1": "this PC", "::1": "this PC", "192.168.1.20": "this PC", "100.90.1.1": "this PC",
                           "100.101.102.103": "tailnet", "100.64.0.1": "tailnet", "100.127.255.254": "tailnet",
                           "fd7a:115c:a1e0::53": "tailnet", "::ffff:100.70.0.1": "tailnet",
                           "100.128.0.1": "wifi", "100.63.255.255": "wifi", "192.168.1.31": "wifi", "10.0.0.7": "wifi",
                           "fe80::1%wlan0": "wifi", "not an address": "wifi"}.items():
            self.assertEqual(network_of(addr, own), want, addr)

    def test_three_devices_and_roles(self) -> None:
        ph = Session("phone", "192.168.1.31", ["192.168.1.20"], True, next(iter(UAS)))
        win = Session("studio", "100.101.102.103", ["100.90.1.1"], False, list(UAS)[4])
        here = Session("studio", "127.0.0.1", ["127.0.0.1"], False, list(UAS)[6])
        self.assertEqual([(s.device, s.browser, s.network, s.secure) for s in (ph, win, here)],
                         [("iPhone", "Safari 17", "wifi", True), ("Windows PC", "Edge 141", "tailnet", False),
                          ("Linux PC", "Chrome 140", "this PC", False)])
        self.assertEqual(len({ph.id, win.id, here.id}), 3)
        now = time.monotonic()
        self.assertEqual(ph.role(now), ("viewer", []))
        ph.showing = "face"
        self.assertEqual(ph.role(now)[0], "face")
        ph.drive_t = now - 0.5
        self.assertEqual(ph.role(now)[0], "controller")
        ph.nav_t = now - 0.5
        self.assertEqual(ph.role(now), ("brain", ["perception", "navigation"]))
        self.assertEqual(ph.role(now + 3)[0], "face")                    # both went stale
        app = Session("app", "192.168.1.40", [], False, list(UAS)[-2])
        self.assertEqual((app.role(now)[0], app.role(now, owns_robot=True)[0]), ("viewer", "brain"))
        self.assertEqual(Session("face", "192.168.1.31", [], True, "").role(now)[0], "face")
        m = ph.message(now)
        self.assertEqual(set(m), {"id", "kind", "name", "device", "browser", "addr", "network", "secure", "since",
                                  "last_activity", "role", "computing"})


if __name__ == "__main__":
    unittest.main()
