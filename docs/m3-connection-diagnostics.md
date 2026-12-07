# Offline M3 connection diagnostics

The DAP endpoint exposes a task-context firmware snapshot through
`ps_dap_get_diagnostics` in `firmware/overlay/dap_diagnostics.h`. Initialize the
DAP endpoint before reading it. The snapshot uses the endpoint's existing
cross-core critical section. Read a single snapshot for all fields. Workers
observe commands already accepted by the endpoint. Diagnostics issue no
additional transfers and do not alter the USB interface.

| Field | Evidence and lifetime |
| --- | --- |
| Logical mode | Unknown on startup, when a new USB session opens, or after recovery until a command establishes mode. A completed SWD Connect reports SWD. A completed Disconnect, a disabled Connect response or an endpoint retirement reports disconnected. These states describe the protocol session. |
| Requested SWD clock | An accepted SWJ Clock request supplies the requested Hz. Zero means unavailable. A pre-Connect request can supply configuration for the initial connection. A replacement request, retirement, repeated Connect, timeout or disconnect invalidates the older evidence. A measured rate is unavailable. |
| Protocol errors | A saturating count and most recent category for the current USB generation. Counts are per failed command or endpoint failure, not underlying SWD retries. WAIT, FAULT and non-ACK statuses come from the existing transfer result. A dummy transfer outside SWD gives a protocol error. A new USB generation clears the history, with a USB error recorded if that generation started because of an endpoint failure. |
| DP identification | A successful standalone DP SELECT write to bank zero followed by a successful standalone DP address-zero read can establish a raw 32-bit DPIDR. This identifies a debug-port design. Physical attachment, a unique device, model, voltage and electrical state are unavailable. A missing bank observation, AP read, batched read, short result, unsuccessful transfer, or implausible ID supplies no new identity. |

Observed identity expires at 2.5 seconds and the stale snapshot clears the raw
value. A new transfer or sequence retires prior identity evidence before
execution. Unknown/ambiguous bank changes, unsuccessful transfers, connection
changes and session retirement discard the bank evidence. A reset or fault
cannot publish a worker response from a retired generation. Commands and results
are processed under the existing ownership rules with bounded packet inspection
and no polling or extra target traffic.

The existing LCD requested-clock field consumes this snapshot at its bounded
publication cadence. Its displayed value may lag until the owner and renderer
update. The renderer and its scheduling policy remain as in M2. The stored
error and DPIDR fields are available to firmware consumers through the snapshot.

Run `PYTHONDONTWRITEBYTECODE=1 sh firmware/tools/test_host.sh` for the host
suite. The endpoint integration test exercises the production reducer with
mocked responses and injected session transitions. It covers the distinction
between connect success and evidence-backed identity, bank selection,
freshness, suspend/reset/timeout, and transport error categories. Native
compilation uses the pinned [offline build procedure](m1-board-port.md).
These checks establish software behavior and link invariants. Electrical and
physical qualification remain open.
