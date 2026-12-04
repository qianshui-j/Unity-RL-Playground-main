"""Poll the Nav2 lifecycle without coupling the operator to old task demos."""

import time

from lifecycle_msgs.srv import GetState


def refresh_nav_lifecycle(bridge):
    now = time.monotonic()
    if not hasattr(bridge, 'nav_lifecycle_requested_at'):
        bridge.nav_lifecycle_requested_at = {}
    for name, client in bridge.nav_lifecycle_clients.items():
        future = bridge.nav_lifecycle_futures.get(name)
        if future is not None and not future.done():
            requested_at = bridge.nav_lifecycle_requested_at.setdefault(name, now)
            if now - requested_at < 2.0:
                continue
            future.cancel()
            bridge.nav_lifecycle_futures.pop(name, None)
            bridge.nav_lifecycle_requested_at.pop(name, None)
            bridge.nav_lifecycle_seen[name] = (False, now)
            future = None
        if future is not None:
            try:
                active = future.result().current_state.label == 'active'
            except Exception:
                active = False
            bridge.nav_lifecycle_seen[name] = (active, now)
        if client.service_is_ready():
            bridge.nav_lifecycle_futures[name] = client.call_async(GetState.Request())
            bridge.nav_lifecycle_requested_at[name] = now
        else:
            bridge.nav_lifecycle_seen[name] = (False, now)
            bridge.nav_lifecycle_futures.pop(name, None)
            bridge.nav_lifecycle_requested_at.pop(name, None)
