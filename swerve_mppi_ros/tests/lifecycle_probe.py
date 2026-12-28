# Copyright 2026 zz990099
# SPDX-License-Identifier: Apache-2.0

"""Poll Nav2 lifecycle state without blocking the physical startup deadline."""


class LifecycleProbe:

    def __init__(self, client, request):
        self.client = client
        self.request = request
        self.pending = None
        self.sent = -1.0
        self.diagnostics = {
            'requests': 0, 'timeouts': 0, 'last_state': None, 'service_ready': False,
        }

    def poll(self, now):
        ready = self.client.service_is_ready()
        self.diagnostics['service_ready'] = ready
        if self.pending is not None:
            if now - self.sent >= 1.0 or not ready:
                # An unanswered GetState must not occupy the whole 90 s window.
                self.client.remove_pending_request(self.pending)
                self.pending.cancel()
                self.pending = None
                self.diagnostics['timeouts'] += 1
                print(f'GetState request expired: {self.diagnostics}', flush=True)
            elif self.pending.done():
                state = self.pending.result().current_state
                self.pending = None
                self.diagnostics['last_state'] = state.label
                return state.id
        if ready and self.pending is None and now - self.sent >= 0.2:
            self.pending = self.client.call_async(self.request())
            self.sent = now
            self.diagnostics['requests'] += 1
        return None
