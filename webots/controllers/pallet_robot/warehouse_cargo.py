"""Conservative cargo estimate from final-warehouse dispatch messages.

This is a dispatch proxy, not an attachment or load-presence sensor. A pallet
that falls off after pickup may still be reported as in_transit. No ground
truth poses, navigation, or supervisor access are used by this module.
"""
import json
import math
from cargo_motion_gate import LOAD_TO_MOTION


class WarehouseCargoState:
    def __init__(self, timeout_s=1.2, lowered_m=0.015):
        self.timeout_s = timeout_s
        self.lowered_m = lowered_m
        self.last_seq = -1
        self.last_time = None
        self.order_id = None
        self.order_profile = None
        self._load = None
        self.reason = 'waiting for warehouse status'
        self.last_status = None

    def ingest(self, message, now):
        """Consume final-warehouse status; ignore unrelated radio replies."""
        if not isinstance(message, dict) or message.get('type') != 'warehouse_status':
            return
        try:
            seq = message['seq']
            stamp = message['simulation_time_s']
            if type(seq) is not int or seq < 0:
                raise ValueError('invalid sequence')
            if seq <= self.last_seq:
                return
            if (type(stamp) not in (int, float) or not math.isfinite(stamp)
                    or stamp > now + 0.05 or now - stamp > self.timeout_s
                    or (self.last_time is not None and stamp < self.last_time)):
                raise ValueError('invalid or stale timestamp')
            if message.get('schema_version') != 1 or message.get('frame') != 'warehouse' or 'gates' not in message:
                raise ValueError('not final warehouse status')
            orders = message['output_pallets']
            if not isinstance(orders, list):
                raise ValueError('invalid order list')
            by_id = {}
            for order in orders:
                ident, profile, status = order['id'], order['profile'], order['status']
                if (not isinstance(ident, str) or not ident or ident in by_id
                        or not isinstance(profile, str) or profile not in LOAD_TO_MOTION or profile == 'empty'
                        or status not in ('feeding', 'ready', 'in_transit', 'delivered')):
                    raise ValueError('invalid order')
                by_id[ident] = (profile, status)
        except (KeyError, TypeError, ValueError, OverflowError):
            self.invalidate('invalid warehouse status')
            return

        self.last_seq = seq
        self.last_time = stamp
        self.last_status = message
        self._load = None
        active = [(ident, profile) for ident, (profile, status) in by_id.items()
                  if status == 'in_transit']
        if len(active) > 1:
            self.reason = 'multiple orders in transit'
            return
        if self.order_id is not None:
            previous = by_id.get(self.order_id)
            if previous == (self.order_profile, 'delivered'):
                self.order_id = self.order_profile = None
            elif previous != (self.order_profile, 'in_transit'):
                self.reason = 'tracked order missing or changed without delivery confirmation'
                return
        if active:
            ident, profile = active[0]
            if self.order_id is not None and (ident, profile) != (self.order_id, self.order_profile):
                self.reason = 'tracked order conflict'
                return
            self.order_id, self.order_profile = ident, profile
            self._load = profile
            self.reason = 'warehouse pickup status'
        else:
            self._load = 'empty'
            self.reason = 'no in-transit order'

    def invalidate(self, reason):
        self._load = None
        self.reason = reason

    def load(self, now, lift_height):
        """Return profile or None to block travel; retain cargo during retreat."""
        if self.last_time is None or not 0 <= now - self.last_time <= self.timeout_s:
            return None, 'waiting for fresh warehouse status'
        if self._load is None:
            return None, self.reason
        if not math.isfinite(lift_height):
            return None, 'invalid lift reading'
        if self._load == 'empty' and lift_height > self.lowered_m:
            return None, 'raised lift without pickup confirmation; lower or wait'
        return self._load, self.reason

    def poll(self, receiver, now):
        """Drain receiver once per step. Share last_status with other modules.

        Do not create another independent consumer of this receiver queue.
        Returns command replies and other non-status packets for future callers.
        """
        other = []
        if receiver is None:
            self.invalidate('warehouse receiver missing')
            return other
        while receiver.getQueueLength():
            try:
                message = json.loads(receiver.getString())
                if isinstance(message, dict) and message.get('type') == 'warehouse_status':
                    self.ingest(message, now)
                elif isinstance(message, dict):
                    other.append(message)
                else:
                    self.invalidate('invalid warehouse radio message')
            except (ValueError, UnicodeError):
                self.invalidate('invalid warehouse radio message')
            finally:
                receiver.nextPacket()
        return other
