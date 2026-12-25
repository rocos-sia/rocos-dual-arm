"""Simulation SDK. Action stamps are local monotonic ns. LAN feedback uses Unix ns."""
from contextlib import contextmanager
from _rocos_robot import Client, Phase, Receipt, RobotAction, RobotState

LEFT_ARM, RIGHT_ARM, LEFT_HAND, RIGHT_HAND = 1, 2, 4, 8
ALL = 15


class RobotClient:
    """Use one application thread per handle. Additional observers need no lease."""

    def __init__(self, domain=78, namespace="bench"):
        self._client = Client(domain, namespace)
        self._mask = 0

    def acquire(self, mask=ALL):
        state = self._client.acquire(mask)
        self._mask = mask
        self._sizes=(7,7,*state.hand_dof)
        return state

    def get_observation(self):
        return self._client.get_observation()

    def _action(self, value):
        if isinstance(value, RobotAction):
            return value
        return RobotAction(value, self._mask)

    def send_action(self, action=None, *, left_arm=None, right_arm=None,
                    left_hand=None, right_hand=None, sampled_ns=0):
        groups = (left_arm, right_arm, left_hand, right_hand)
        if action is not None:
            if any(g is not None for g in groups):
                raise ValueError("choose a vector or named groups")
            target = self._action(action)
        else:
            if not self._mask:
                raise RuntimeError("no live lease")
            q = []
            for i, (values, size) in enumerate(zip(groups, self._sizes)):
                if (values is not None) != bool(self._mask & (1 << i)):
                    raise ValueError("provide exactly the acquired resources")
                if values is not None and len(values) != size:
                    raise ValueError("incorrect group dimension")
                q.extend([0] * size if values is None else values)
            target = self._action(q)
        return self._client.send_action(target, sampled_ns)

    def send_action_chunk(self, actions, dt=0.05, *, start_ns=0, append=False, sampled_ns=0):
        if not 1 <= len(actions) <= 64:
            raise ValueError("expected 1..64 actions")
        return self._client.send_action_chunk(
            [self._action(a) for a in actions], round(dt * 1e9), start_ns, append, sampled_ns
        )

    def finish(self):
        try:
            return self._client.finish()
        finally:
            self._mask = 0

    def abort(self):
        try:
            return self._client.abort()
        finally:
            self._mask = 0

    @contextmanager
    def control(self, mask=ALL):
        self.acquire(mask)
        try:
            yield self
        except BaseException as error:
            try:
                self.abort()
            except RuntimeError as stop_error:
                raise stop_error from error
            raise
        else:
            self.finish()
