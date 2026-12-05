# Offline M2 LCD integration

The normal boot path establishes dark LCD pins on core 0 before the scheduler starts. It adds one core-0 LCD task at idle priority + 1, below USB at idle + 2. DAP retains its existing core-1 affinity and priority. The candidate keeps the offline guard set and USB VID/PID 0000:0000. An ordinary guarded boot requests LCD emergency park before it parks GP2–5. Transport and the LCD task stay inactive.

## Scheduling

The pinned preemptive SMP configuration has a 20 kHz tick, core affinity, time slicing and simultaneous different-priority tasks. The LCD owner delays ten ticks per iteration, nominally 450–500 µs before any scheduling delay. It accepts at most one service step per 400 µs without catch-up, and leaves FIFO, initialization and backoff waits for later iterations. Under 400–800 µs spacing, the expected 25 calls per longest span take at most 20 ms when the FIFO drains as expected. This estimate assumes each batch shifts before the next call and does not include an abnormal peripheral stall. The span still expires at 30 ms. Eight callbacks without progress trigger the existing finite fault policy.

The task is preemptible and holds no application lock during panel work. The step can format one status snapshot or render one 32-pixel span and perform bounded peripheral work. It never calls USB, DAP, the transport lock, or the watchdog. USB and DAP each add a constant owner-status check per pass and publish once per 50 ms or less often. The new task does add FreeRTOS delay/dispatch, shared SRAM and bus work. The code gives operation counts and conditional spacing bounds. It leaves real scheduler interference, ISR delay, bus contention and stack high-water for measurement.

A single gap above 800 µs resynchronizes service without catching up or spending the bus-fault budget. In-flight SPI deadlines continue to use elapsed wall time. If a delayed dispatch contributes to expiry, the service discards the transaction without retrying it or charging a bus fault. Two consecutive late gaps or a gap of 30 ms or more also park the panel. After a scheduler-related park, four consecutive timely dispatches allow reinitialization. Hardware failures observed with timely service still use the existing three-cycle latch and no-progress limit. If delivery of dispatches stops entirely, software cannot promise a prompt dark transition. The 3,000 ms watchdog and DAP heartbeat rules retain their existing owner and timing.

The model still needs about 13.5 seconds to redraw a frame at 500 µs cadence, with first light around 13.7 seconds. At 700 µs cadence the independent review modeled first light around 19 seconds. Throughput and status age remain separate runtime acceptance work. The decoder still freezes status for each frame.

The USB owner opens UART1 with the pads disconnected. It resets the peripheral, programs the pinned SDK's effective baud divisors, framing and FIFO with UARTEN clear, then enables UART and attaches the same GPIOs. This avoids the enabled-UART configuration delays on initial open and line-coding changes. The existing reset-completion handshake and DTR gating remain in place.

## Status

Each transport owner publishes one atomic mailbox, with an odd/even sequence and a split 64-bit timestamp. A display read makes one bounded attempt and rejects a publication in flight or a changed sequence. Aligned native ARM loads and stores with barriers provide the cross-core ordering. No reader or writer acquires a lock. Each owner is coherent independently. A frame can combine owner samples with different timestamps.

The DAP slot contains the last accepted requested clock. The USB slot reports whether the UART worker serviced any bytes in the previous sample interval. Invalid, contended or at least 250 ms old samples are formatted as unknown or unavailable. A complete frame holds a frozen sample and can visibly lag the owners while it draws. Requested Hz conveys neither effective nor measured rate. Measured rate, SWD activity, an aggregate error count and target identity remain unavailable. Firmware version stays unavailable in this status path.

## Fault containment

The fatal path preserves GP2–5 pad output-disable and pull clearing. It also requests BL low, CS high, reset low and high impedance for SCK, MOSI and D/C through RP2040 IO_BANK0 overrides. Normal display writes update only SIO state, pulls and the FUNCSEL field. They leave the emergency fields untouched even if a peer faults between a mux register read and its masked write. Both cores can repeat the emergency set/clear sequence. The fatal path keeps its single watchdog call and full reset fallback, with no SPI wait. A watchdog-marked reboot or ordinary offline boot asserts the LCD overrides before parking.

The emergency sequence is ordered and contains multiple bus writes. A peer can continue between writes. Whole-chip reset clears the overrides, and GP25's external pull-up can illuminate before software ownership or during reset. The path depends on entry into the emergency handler and usable memory, clocks and register access. The offline changes establish containment requests and ownership boundaries. Physical fail-dark, exact orientation/offsets, electrical behavior and transport performance remain qualification gates.
