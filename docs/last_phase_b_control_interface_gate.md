# Last Phase B control-interface gate

The independent B generator and shadow ROS node do not modify Phase A or
Control and publish only `/behavior/static/candidate`. They are intentionally
not connected to the selector input or `/planning/*` control topics.

Two minimal interfaces are required before a real A → B → A drive can be made
coherent. Neither is implemented without user approval.

1. **Atomic selected-plan input to Control.** Add an optional `BehaviorPlan`
   subscription. A B message must update path, positive target speed,
   target-error and avoidance/control state in one callback. With no active B
   message, the existing A subscriptions and all existing PP/PID behavior stay
   unchanged. This avoids treating arrival order of four legacy topics as a
   planning-cycle identity.
2. **External behavior ownership input to Phase A normal safety.** While B is
   selected, A must continue producing its normal reference and nominal speed,
   but must not latch its original-path obstacle or boundary result against a
   vehicle intentionally following B's selected adjacent-lane path. Sensor
   readiness, localization validity and other non-path-specific A safety gates
   remain active. B already checks its selected full-body path against the
   verified road surface, HD-map forbidden/physical boundaries and the newest
   atomic LiDAR footprint frame. When B reports completion, A resumes normally
   without reset, restart, HOLD or low-speed recovery.

Remapping or filtering A's sensor input is not an acceptable substitute: it
would hide real observations. Restarting/resetting A after it enters `BLOCKED`
is also excluded. The interface must be explicit behavior ownership, default
to A, and have no effect when B is absent.
