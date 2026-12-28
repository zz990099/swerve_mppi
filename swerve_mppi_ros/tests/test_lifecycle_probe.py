# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Test bounded lifecycle polling with a simulated monotonic clock."""

from concurrent.futures import Future
import unittest
from unittest.mock import Mock

from lifecycle_probe import LifecycleProbe


class TestLifecycleProbe(unittest.TestCase):

    def test_lost_response_does_not_block_activation(self):
        client = Mock()
        client.service_is_ready.return_value = True
        first, second = Future(), Future()
        client.call_async.side_effect = [first, second]
        probe = LifecycleProbe(client, object)
        self.assertIsNone(probe.poll(0.0))
        self.assertIsNone(probe.poll(0.99))
        self.assertEqual(client.call_async.call_count, 1)
        self.assertIsNone(probe.poll(1.0))
        client.remove_pending_request.assert_called_once_with(first)
        self.assertTrue(first.cancelled())
        second.set_result(Mock(current_state=Mock(id=3, label='active')))
        self.assertEqual(probe.poll(1.01), 3)
        self.assertEqual(probe.diagnostics['timeouts'], 1)
        self.assertEqual(probe.diagnostics['last_state'], 'active')

    def test_inactive_and_unavailable_are_not_success(self):
        client = Mock()
        client.service_is_ready.return_value = False
        probe = LifecycleProbe(client, object)
        self.assertIsNone(probe.poll(0.0))
        client.call_async.assert_not_called()
        client.service_is_ready.return_value = True
        pending = Future()
        client.call_async.return_value = pending
        self.assertIsNone(probe.poll(1.0))
        pending.set_result(Mock(current_state=Mock(id=2, label='inactive')))
        self.assertEqual(probe.poll(1.05), 2)
        self.assertIsNone(probe.poll(1.1))
        self.assertEqual(client.call_async.call_count, 1)
        self.assertIsNone(probe.poll(1.3))
        self.assertEqual(client.call_async.call_count, 2)
