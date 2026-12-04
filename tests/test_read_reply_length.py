"""Run with: python -m unittest discover -s tests -v (requires pyserial)."""

import unittest

from scservo_sdk.protocol_packet_handler import protocol_packet_handler
from scservo_sdk.scservo_def import COMM_RX_CORRUPT, COMM_RX_TIMEOUT, COMM_SUCCESS


class MemoryPort(object):
    """Provide a queued status reply to the real packet parser, without hardware."""

    def __init__(self, reply):
        self.reply = bytearray(reply)
        self.is_using = False

    def readPort(self, count):
        data = self.reply[:count]
        del self.reply[:count]
        return data

    def clearPort(self):
        pass

    def writePort(self, packet):
        return len(packet)

    def setPacketTimeout(self, length):
        pass

    def isPacketTimeout(self):
        return not self.reply


class ReadReplyLengthTests(unittest.TestCase):
    def assert_reply(self, payload, length, expected, error=0, corrupt=False):
        if payload is None:
            reply = []
        else:
            reply = [0xFF, 0xFF, 3, len(payload) + 2, error] + payload
            reply.append(~sum(reply[2:]) & 0xFF)
            if corrupt:
                reply[-1] ^= 1

        for protocol_end in (0, 1):
            for method in ('readRx', 'readTxRx'):
                with self.subTest(protocol_end=protocol_end, method=method,
                                  length=length):
                    port = MemoryPort(reply)
                    handler = protocol_packet_handler(port, protocol_end)
                    if method == 'readRx':
                        actual = handler.readRx(3, length)
                    else:
                        actual = handler.readTxRx(3, 63, length)
                    self.assertEqual(expected, actual)
                    self.assertFalse(port.is_using)

    def test_valid_one_two_and_four_byte_replies(self):
        for length in (1, 2, 4):
            payload = list(range(1, length + 1))
            self.assert_reply(payload, length, (payload, COMM_SUCCESS, 0))

    def test_rejects_position_reply_for_temperature_read(self):
        self.assert_reply([0x4A, 0x0B], 1, ([], COMM_RX_CORRUPT, 0))

    def test_rejects_short_reply(self):
        self.assert_reply([0x4A], 2, ([], COMM_RX_CORRUPT, 0))

    def test_rejects_empty_acknowledgement(self):
        self.assert_reply([], 1, ([], COMM_RX_CORRUPT, 0))

    def test_preserves_device_error_flags(self):
        self.assert_reply([74], 1, ([74], COMM_SUCCESS, 4), error=4)

    def test_preserves_device_error_flags_on_length_mismatch(self):
        self.assert_reply([0x4A, 0x0B], 1, ([], COMM_RX_CORRUPT, 4), error=4)

    def test_rejects_bad_checksum(self):
        self.assert_reply([74], 1, ([], COMM_RX_CORRUPT, 0), corrupt=True)

    def test_preserves_timeout_result(self):
        self.assert_reply(None, 1, ([], COMM_RX_TIMEOUT, 0))


if __name__ == '__main__':
    unittest.main()
