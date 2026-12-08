# TODO list

## Problems

- [x] names need to be in package/name format everywhere
- [x] better docs
- [x] BUG: handle "'" in db queries
- [x] BUG: escape db function variables
- [x] document deferred launch-runner support and planned replacement for current ROS2 launch incompatibilities
- [x] restore launch-runner support once the replacement approach is ready
- [x] add descriptions to packages with TODO in package.xml
- [x] standardise trigger prototype
- [x] bump cmake min version to 3.16
- [ ] check thread safety for runner execution threads
- [ ] add note on threaded execution in base trigger function

## Capability Lifecycle And Launch

- [x] Share capabilities2 server and launch-proxy configuration through launch arguments
- [x] Add a proxy setting to disable child-log action feedback while retaining status feedback and independent ROS log mirroring; focused tests and affected package builds passed.
- [ ] Complete context-aware provider selection for generated plans when multiple semantic interfaces or direct providers are available, or their dependencies conflict. Generic runnable descriptors are omitted when a semantic interface exists; direct semantic providers take precedence over inherited generic providers for their wrapper. Descriptor regressions cover generic-only, semantic replacement, multiple wrappers, and direct-provider alternatives.
- [ ] Complete synchronization and thread-safety review for compatible runner reuse, bond claims, provider/configuration conflicts, and concurrent acquisition; reuse and conflict checks are implemented. Shared action and service runners still hold per-execution state in members, and action cancellation while a goal is awaiting acceptance needs a bounded lifecycle.
- [ ] Validate dependency ownership and exact rollback across remaining failure and bond-break cases. Per-parent dependency bonds and the `release_dependencies` helper are implemented.
- [ ] Extend the nested dependency rollback regression to additional failure
	paths. A failed dependency with unconfirmed shutdown now retains its own
	dependencies without an immediate second stop; unrelated frees are ignored,
	and cyclic dependencies fail with acquired claims released. Automatic
	reconciliation and end-to-end plan setup/timeout rollback remain open.
- [x] Return explicit success or failure for use, connect, and trigger requests and rebuild affected service consumers.
- [ ] Extend lifecycle tests for shared runners and dependencies, failed startup rollback, conflicting providers, repeated claims, and bond-break cleanup. Focused server tests now include repeated bond-break cleanup while another parent retains the shared dependency; client tests cover separate bond claims.
- [x] Investigate why stopping the earlier launch coincided with SLAM receiving SIGINT during plan handoff: the generated plan selected a waypoint provider with a conflicting Nav2 dependency. A later run using the TurtleBot provider retained Nav2 and SLAM through handoff and completed navigation.
- [x] Isolate launch files in separate ROS launch supervisor processes and wait for confirmed shutdown before releasing dependencies. Tests cover unrelated concurrent launches, delayed actions, ordered dependency restart, and rejected startup cleanup.
- [ ] Reconcile unconfirmed launch shutdowns automatically after the proxy action has timed out; inspect and clean up remaining processes before restarting the proxy.
- [x] Avoid cancelling already-completed action goals during runner cleanup. Action-server regressions cover completed, active, and rejected goals and stop during result processing; a terminal cancellation response is handled as a normal race outcome.

### Selection, Rollback, And Concurrency Work

- [ ] Prefer a robot-local catalog containing only applicable providers, with
	explicit managed or external dependency bindings for each stack. Add an
	explicit robot/ownership context filter only for deployments that intentionally
	expose multiple robots or alternative ownership profiles in one catalog.
	Define how the selected policy reaches discovery, generation, validation, and
	dispatch; do not treat an LLM's provider choice as an ownership policy.
- [ ] Resolve the complete plan's dependency graph against the selected catalog
	and ownership policy before acquisition or automatic dispatch. Reject missing, ambiguous, conflicting,
	or unauthorized bindings with actionable diagnostics, including incompatible
	provider/configuration choices for a shared dependency. Do not silently fall
	back to a managed stack; protect against context or running-state changes
	between resolution and acquisition. Preserve explicit generic validation
	without making generic pairs automatic choices for the wrong robot.
- [ ] Exercise direct versus inherited semantics, multiple robots, explicitly
	named providers, generated plans, competing dependencies, and context changes.
	Confirm an unsafe generated plan cannot be automatically queued or dispatched;
	`FabricGeneratePlanRunner` currently queues its result automatically.
- [ ] Treat acquisition as a per-attempt transaction: record each claim and
	connection, release only that attempt's resources in reverse dependency
	order after rejection, failure, cancellation, or bond break, and retain
	dependencies with other claims. The existing per-parent dependency bonds and
	`release_dependencies` are a starting point, not proof of every path.
- [ ] Inject failures at each dependency/start/connect/trigger stage; verify
	exact remaining claims, repeated cleanup, shared-parent survival, and no
	duplicate stop. For unconfirmed shutdown, retain the existing protective
	state until reconciliation confirms what is running; do not claim rollback
	succeeded or start a replacement prematurely.
- [ ] Choose and enforce a concurrency contract for shared runners. Either
	reject/serialize overlapping executions per runner, or move all mutable
	per-execution state and callback lifetime into separately synchronized
	contexts keyed by bond and instance; audit derived runners as well. Protect
	service completion synchronization and ensure late replies cannot access
	destroyed state. A mutex around the action goal handle alone is insufficient.
- [ ] Default exclusive device commands to serialized execution by the actual
	shared resource, not just by runner name: different capabilities can control
	the same base, arm, gripper, microphone, or camera. Define admission, queue
	bounds, ordering, timeout, cancellation, and shutdown; check whether each
	perception service uses a device or existing data before choosing a policy.
	Even serialized runs need correctly owned callback state and safe shutdown.
- [ ] Test simultaneous claims and triggers, distinct requests/results and
	events, targeted cancellation, delayed action acceptance, rejection, late
	service replies, bond break, shutdown, and bounded timeouts. Confirm stopping
	one execution cannot cancel or corrupt another. Do not enable overlapping
	Fabric plans until both runner and plan-ownership contracts are verified.

## Features

- [x] try using ros package to find exports automatically
- [x] improve the event system
- [ ] implement provider definition handling in runner
- [ ] move to established db handler lib
- [ ] better bt runner impl
- [ ] db traits: identifiable, modifiable, soft_deleteable, header, remappable, predicateable

## Refactoring

- [x] remove fan out project work
- [x] merge various system runners into base runner package
- [x] custom logger needs to be removed
- [x] events should be incorporated as core function
- [x] server, runner base, api have event
- [ ] increment package versions
- [ ] interfaces and providers for cap caps
