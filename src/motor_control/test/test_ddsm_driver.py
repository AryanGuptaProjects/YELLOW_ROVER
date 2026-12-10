"""Unit tests for DDSM Driver HAT JSON feedback parsing, errors, and mock client."""

import unittest

from motor_control.ddsm_hat_driver import (
    DdsmSerialError,
    MockDdsmHatClient,
    SerialDdsmHatClient,
    parse_feedback_json,
)


class TestDdsmDriver(unittest.TestCase):
    def test_parse_feedback_variants(self) -> None:
        fb1 = parse_feedback_json('{"T":10032,"id":1,"rpm":45,"pos":1024,"cur":0.8,"tem":32,"err":0}\n')
        self.assertIsNotNone(fb1)
        self.assertEqual(fb1.motor_id, 1)
        self.assertEqual(fb1.rpm, 45.0)
        self.assertEqual(fb1.position_raw, 1024)
        self.assertAlmostEqual(fb1.current, 0.8)
        self.assertAlmostEqual(fb1.temperature, 32.0)
        self.assertEqual(fb1.error, 0)

        fb2 = parse_feedback_json('{"id":4,"vel":-30,"temp":29}')
        self.assertIsNotNone(fb2)
        self.assertEqual(fb2.motor_id, 4)
        self.assertEqual(fb2.rpm, -30.0)
        self.assertAlmostEqual(fb2.temperature, 29.0)

    def test_parse_invalid_lines(self) -> None:
        self.assertIsNone(parse_feedback_json(''))
        self.assertIsNone(parse_feedback_json('not json'))
        self.assertIsNone(parse_feedback_json('{"id":1}'))

    def test_mock_client_lifecycle(self) -> None:
        client = MockDdsmHatClient()
        client.initialize([1, 2, 3, 4], heartbeat_ms=1000)

        fb = client.set_speed(2, -42.4, act=3)
        self.assertIsNotNone(fb)
        self.assertEqual(fb.motor_id, 2)
        self.assertEqual(fb.rpm, -42.0)
        self.assertEqual(fb.temperature, 30.0)
        self.assertGreater(fb.current, 0.0)

        info = client.query_info(2)
        self.assertIsNotNone(info)
        self.assertEqual(info.rpm, -42.0)

        client.reconnect()
        client.stop_all([1, 2, 3, 4])
        self.assertEqual(client.query_info(2).rpm, 0.0)

    def test_serial_missing_port_raises_ddsm_error(self) -> None:
        with self.assertRaises((DdsmSerialError, RuntimeError)):
            SerialDdsmHatClient(port='/dev/nonexistent_ddsm_port', baudrate=115200, timeout=0.03)

    def test_serial_deferred_open_allows_reconnect_retry(self) -> None:
        try:
            client = SerialDdsmHatClient(
                port='/dev/nonexistent_ddsm_port',
                baudrate=115200,
                timeout=0.03,
                open_on_init=False,
            )
        except RuntimeError:
            self.skipTest('pyserial is not installed in this environment')
        with self.assertRaises(DdsmSerialError):
            client.reconnect()


if __name__ == '__main__':
    unittest.main()
