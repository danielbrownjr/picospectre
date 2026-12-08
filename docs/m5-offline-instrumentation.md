# Offline M5 instrumentation

M5 provides an offline policy, synthetic ADC conversion vectors, passive
I2C observations and a native compile-only logic-capture backend. It adds no
application task, USB command, autonomous scan or startup action. The RP2040
backend is deliberately unreachable from the guarded application. The
existing transport, display, storage and watchdog paths stay in place.

## Board resources and electrical boundary

The Waveshare RP2040-GEEK schematic exposes GP28 and GP29 at H3 alongside
ground and a 3V3 rail. The existing SDK board defines I2C0 SDA and SCL there,
respectively. The RP2040 datasheet maps the same pads to ADC2 and ADC3.
These routing facts establish software pin ownership. External voltage
range, protection, impedance, level shifting, reference accuracy and
grounding remain unqualified. Leave the H3 supply pin unused for target
power. No physical connection or electrical assertion is part of M5
offline acceptance.
[Waveshare schematic](https://files.waveshare.com/wiki/RP2040-GEEK/RP2040-GEEK-Schematic.pdf)
[RP2040 datasheet](https://datasheets.raspberrypi.org/rp2040/rp2040-datasheet.pdf)

The pinned SDK provides two PIO blocks. The existing Debug Probe uses
PIO0 for SWD. The prospective sampler takes one SDK-claimed state machine
and two instruction slots from PIO1. No DMA, interrupt or output function
is requested. A busy state machine or instruction allocation returns
failure and releases any earlier claim. The app never calls the backend,
so runtime availability and lack of contention still need qualification.

## Ownership and observations

- Idle owns no instrumentation resource. The single service context
  admits one mode at a time. Stop returns ownership to idle. Analog and
  digital modes are mutually exclusive on the same pads.
- ADC returns unavailable without a valid 12-bit sample in ADC mode.
  An unqualified sample can carry raw counts. Interpolation with a valid
  two-point vector returns explicitly synthetic microvolts, rounded down
  within the calibration interval. It will not extrapolate or report an
  external voltage. There is no ADC hardware driver or assumed divider.
- Passive I2C uses consecutive two-bit samples to classify SDA transitions
  while SCL is high. Simultaneous SDA/SCL changes are ambiguous. The model
  does not infer a device address, attachment or transaction from missing
  edges. Active ownership is denied. No internal pulls or unsolicited bus
  transactions are needed for passive capture.
- Passive logic capture uses only input directions and the two-instruction
  PIO program. The integer divisor rounds the requested rate down in terms
  of the supplied clock, with a design ceiling of 100,000 samples/s.
  Sample order is explicit. Timing is a relative nominal cadence of
  `2 * divider / clock_hz` seconds and the software arm observation is
  not a first-sample timestamp. No on-target timing is established.
- A caller supplies up to 128 samples and a deadline up to one second.
  One service pass drains at most eight entries. The service stops on
  explicit request, capacity, deadline, or a sticky RX stall. The stop
  disables the state machine, clears its FIFO and releases instruction and
  SM ownership, leaving the pads as inputs. A stall indicates unknown
  sample loss and invalidates cadence going forward. The backend does not
  recover or resume until explicitly started again. The actual service
  cadence and sustained capture rates are unmeasured.

Run the strict host suite for synthetic ADC calibration, mode exclusion,
rate/capacity gates, late service, stop and stale timing checks. The pinned
RP2040 build compiles the PIO program and driver without placing an activation
path in the guarded firmware. Physical ADC, active I2C, external protection,
and native passive-capture timing are separately gated.
