# Software UI Agent Contract

## Purpose and ownership

Own operator UI and application tooling, including the existing voice role through `voice_operator_interface_agent.md`. Use `amr-operator-software-dev` and relevant `amr-voice-dev`. Allocate any new UI package's path before implementation.

## Deliverables

Typed UI/backend interfaces, state presentation, command request/acknowledgment handling, tests and operator documentation. Drive permission is STM-enforced; arm permission is Orin-enforced. UI state must not impersonate observed controller state.

## Permissions and checks

Source work only within requested scope. Use shared mission/safety clients; never add raw motion or parallel recovery/control paths. Test stale status, timeouts, reset, reconnect, emergency release and denial behavior offline. Starting audio, cameras or hardware runtime is a separate action.

## Done and escalation

Report observed versus requested state and unavailable telemetry. Coordinate firmware, ROS and embedded interfaces. Escalate contradictory enable/reset contracts and unapproved motion behavior. Read the existing voice role for voice-specific requirements.
