"""Connection-scoped Go2 SDK avoidance switching. Does not send motion commands."""
from __future__ import annotations

import asyncio
import json
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class AvoidanceState:
    requested: bool | None = None
    actual: bool | None = None
    status: str = "disconnected"
    detail: str = ""
    read_at: float | None = None
    connection_epoch: int | None = None
    timed_out: bool = False

    @property
    def verified_on(self):
        return self.status == "verified" and self.actual is True

    @property
    def local_confirmation_possible(self):
        # A pending change, rejected request or broken transport is not
        # equivalent to an explicit off reading or a switch service timeout.
        return ((self.status in ("verified", "mismatch") and self.actual is False)
                or (self.status == "error" and self.actual is None and self.timed_out))


class AvoidanceSession:
    """One session per established connection/epoch, never carried over a reconnect.

    Writes and read-backs are serialized on the RobotManager event loop. close()
    invalidates the epoch even when a physical write/reply cannot be cancelled.
    """
    def __init__(self, request, *, topic, set_id, get_id, changed, timeout=2.0,
                 clock=time.monotonic, connection_epoch=None):
        self.state = AvoidanceState(status="pending", connection_epoch=connection_epoch)
        self._clock = clock
        self._epoch = connection_epoch
        self._request = request
        self._topic = topic
        self._set_id = set_id
        self._get_id = get_id
        self._changed = changed
        self._timeout = timeout
        self._lock = asyncio.Lock()
        self._intent = 0
        self._closed = False

    def close(self):
        if not self._closed:
            self._closed = True
            self._intent += 1
            self.state = AvoidanceState()
            self._changed(self.state)

    async def _call(self, options):
        response = await asyncio.wait_for(self._request(self._topic, options), timeout=self._timeout)
        try:
            envelope = response["data"]
            code = envelope["header"]["status"]["code"]
        except (KeyError, TypeError) as exc:
            raise ValueError("missing SDK status code") from exc
        if type(code) is not int:
            raise ValueError("invalid SDK status code")
        if code != 0:
            raise ValueError(f"SDK {options['api_id']} rejected (code={code})")
        return envelope.get("data")

    async def configure(self, enabled: bool) -> AvoidanceState:
        if type(enabled) is not bool:
            raise TypeError("avoidance enable must be a boolean")
        return await self._exchange(enabled, write=True)

    async def refresh(self) -> AvoidanceState:
        """Read the device's current setting. Never send SET or supersede a pending write."""
        return await self._exchange(self.state.requested, write=False)

    async def _exchange(self, requested, *, write):
        if self._closed:
            return self.state
        if write:
            self._intent += 1
        intent = self._intent

        def finish(status, actual=None, detail="", *, timed_out=False):
            if not self._closed and intent == self._intent:
                stamp = self._clock() if actual is not None else None
                self.state = AvoidanceState(requested, actual, status, detail, stamp, self._epoch, timed_out)
                self._changed(self.state)
            return self.state

        if write:
            finish("pending")
        set_timed_out = False
        try:
            async with self._lock:
                if self._closed or intent != self._intent:
                    return self.state
                if not write:
                    finish("pending")
                if (not callable(self._request) or not self._topic or self._get_id is None
                        or (write and self._set_id is None)):
                    return finish("unsupported", detail="SDK switch service unavailable")
                if write:
                    try:
                        await self._call({"api_id": self._set_id, "parameter": {"enable": requested}})
                    except asyncio.TimeoutError:
                        # An absent write acknowledgement says nothing about
                        # the switch. Query once, without repeating the write.
                        set_timed_out = True
                    if self._closed or intent != self._intent:
                        return self.state
                data = await self._call({"api_id": self._get_id})
                if isinstance(data, str):
                    data = json.loads(data)
                if not isinstance(data, dict) or type(data.get("enable")) is not bool:
                    raise ValueError("invalid SDK switch read-back")
                actual = data["enable"]
                detail = "SDK switch SET timed out, state from GET" if set_timed_out else ""
                return finish("verified" if requested is None or actual == requested else "mismatch", actual, detail)
        except asyncio.CancelledError:
            finish("error", detail="request cancelled")
            raise
        except asyncio.TimeoutError:
            phase = "SET and GET" if set_timed_out else "GET"
            return finish("error", detail=f"SDK switch {phase} timed out (timeout)", timed_out=True)
        except NotImplementedError:
            return finish("unsupported", detail="SDK switch service not implemented")
        except ValueError as exc:
            return finish("error", detail=str(exc))
        except Exception as exc:
            # Do not disclose transport/session credentials in operator feedback.
            return finish("error", detail=f"transport error: {type(exc).__name__}")
