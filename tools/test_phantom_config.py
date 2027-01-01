# SPDX-License-Identifier: AGPL-3.0-only
import unittest

import phantom_config


class StatusParsingTests(unittest.TestCase):
    def test_reported_dbm_mapping(self):
        self.assertEqual(phantom_config.reported_dbm(0, 20), -35)
        self.assertEqual(phantom_config.reported_dbm(44, 20), -25)
        self.assertEqual(phantom_config.reported_dbm(60, 20), -40)
        self.assertEqual(phantom_config.reported_dbm(80, 20), -60)
        self.assertEqual(phantom_config.reported_dbm(127, 20), -95)
        self.assertEqual(phantom_config.reported_dbm(60, 30), -30)

    def test_rssi_labels(self):
        self.assertEqual(phantom_config.rssi_label(-49), "Excellent")
        self.assertEqual(phantom_config.rssi_label(-50), "Good")
        self.assertEqual(phantom_config.rssi_label(-55), "Ok")
        self.assertEqual(phantom_config.rssi_label(-60), "Weak")
        self.assertEqual(phantom_config.rssi_label(-70), "Weak")

    def test_parse_status_record(self):
        d = bytearray(phantom_config.STATUS_LEN)
        d[0:3] = bytes([0, 1, 0])
        d[3] = 0
        d[4] = 0b0010
        d[5] = 0b0010
        d[6] = 1
        d[7] = 0xE4  # -28 dBm
        d[8:10] = (-45).to_bytes(2, "little", signed=True)
        d[10] = 42
        d[11] = 20
        d[12:16] = (1234).to_bytes(4, "little")
        d[16:20] = (567).to_bytes(4, "little")
        d[20:24] = (3).to_bytes(4, "little")
        d[24] = 37
        d[25:27] = (240).to_bytes(2, "little")
        d[27] = 0
        d[28] = 18
        d[29:31] = (2000).to_bytes(2, "little")
        d[31] = 0b11
        d[32] = 0
        d[33] = 1
        d[34] = 0
        d[35] = 0
        d[36:38] = (5).to_bytes(2, "little")
        d[38] = 18
        o = 39 + 4  # slot 1
        d[o] = 0b0111
        d[o + 1] = 1
        d[o + 2] = 85
        d[o + 3] = 48

        st = phantom_config.parse_status(bytes(d))
        self.assertEqual(st["version"], (0, 1, 0))
        self.assertEqual(st["mode"], 0)
        self.assertEqual(st["used_mask"], 0b0010)
        self.assertEqual(st["live_mask"], 0b0010)
        self.assertEqual(st["active_slot"], 1)
        self.assertEqual(st["active_dbm"], -28)
        self.assertEqual(st["raw_rssi"], -45)
        self.assertEqual(st["health_pct"], 42)
        self.assertEqual(st["rssi_offset_db"], 20)
        self.assertEqual(st["poll_count"], 1234)
        self.assertEqual(st["reply_count"], 567)
        self.assertEqual(st["relay_count"], 3)
        self.assertEqual(st["rx_gain_pct"], 37)
        self.assertEqual(st["tx_amp"], 240)
        self.assertFalse(st["rx_agc"])
        self.assertEqual(st["session_channel"], 18)
        self.assertEqual(st["poll_period_us"], 2000)
        self.assertTrue(st["auto_retune"])
        self.assertTrue(st["adaptive_poll"])
        self.assertFalse(st["tx_boost"])
        self.assertFalse(st["link_backoff"])
        self.assertFalse(st["auto_tune_active"])
        self.assertFalse(st["auto_tune_done"])
        self.assertEqual(st["auto_tune_best_replies"], 5)
        self.assertEqual(st["auto_tune_best_channel"], 18)
        self.assertFalse(st["slots"][0]["used"])
        self.assertTrue(st["slots"][1]["used"])
        self.assertTrue(st["slots"][1]["has_reply"])
        self.assertTrue(st["slots"][1]["live"])
        self.assertEqual(st["slots"][1]["battery"], 85)
        self.assertEqual(st["slots"][1]["link_rssi"], 48)

    def test_bond_serial(self):
        rec = bytearray(24)
        rec[8:24] = b"TESTCONTROLLER12"
        self.assertEqual(phantom_config.bond_serial(rec), "TESTCONTROLLER12")


if __name__ == "__main__":
    unittest.main()
