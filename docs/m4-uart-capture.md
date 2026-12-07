# Offline M4 passive UART capture

Capture is exclusive with the existing CDC bridge. It uses UART1 GP5 RX at
115200 baud, eight data bits, no parity and one stop bit. Only the USB owner
programs UART1 and its GPIO mux. In capture mode GP4 stays an input without
pulls, UART transmit and DMA stay disabled, and the receive path never consumes
CDC output. Entering capture releases the bridge before enabling RX. Leaving
capture releases the pads and requires a fresh valid DTR assertion for CDC.
USB suspend and re-enumeration cannot drive the pins while capture owns RX.

Capture defaults off. `ps_capture_request` is an internal task-context
interface for future operational control, with one controller. This offline
candidate adds no activation command or USB interface and retains the offline
startup guard. The emergency pad overrides and LCD park remain in place.

Each accepted record has the monotonic 64-bit RP2040 timer sample taken after
the USB owner reads the byte. This is a FIFO dequeue timestamp in microseconds
since boot. It does not measure line-edge time or assign UTC. Ordering is FIFO
and remains stable across the low-word rollover. Timer and counters start
fresh on reboot, so sessions spanning reboots have different timestamp
origins. A segment marker identifies the first persisted sector of each
storage arm, including re-arms within one boot.

The owner reads at most 32 UART entries per service pass. A 256-entry
single-producer, single-consumer queue drops the newest entry when full.
UART error flags increment a separate saturating event count. A hardware
overrun flag does not reveal how many bytes were lost on the wire. The
storage task runs on core 1 at idle priority with no UART, USB or DAP API
calls and no cross-core lock. It may wait on SPI0 only within finite
deadlines. Long waits yield. Neither transport waits for the card or for
queue space. Rates and quiet times in tests are modeled, not measured.

## Storage format

SPI0 uses GP18 SCK, GP19 MOSI, GP20 MISO and GP23 CS on the onboard
microSD socket. GP21 and GP22 are untouched in SPI mode. See the
[Waveshare schematic](https://files.waveshare.com/wiki/RP2040-GEEK/RP2040-GEEK-Schematic.pdf).
The interface requests 400 kHz during initialization and 4 MHz after
SDHC/SDXC capability verification. It uses SD SPI block addressing and
single-block commands. SDSC and MMC are rejected.

The logger accepts only an explicitly provisioned, dedicated raw card.
It does not mount a filesystem or initialize media. Block zero is read-only
and must start with the 14 ASCII bytes `PICOSPECTRE-M4` and two zero bytes,
followed by a four-byte little-endian capacity from 1 to 4096 data sectors.
Bytes 510–511 contain the little-endian CRC-16/XMODEM of bytes 0–509.
Data sectors start at LBA 1 and an unused sector must contain only 0xff.
Generic media, foreign sectors, and torn sectors are rejected. Use of any
physical card, including preparation, remains outside offline qualification.

Each written sector starts with `PSUART1` plus a zero byte, followed by five
little-endian 32-bit values: LBA, record count, cumulative queue drops, UART
error events and unconfirmed storage records. Up to 40 records follow from
byte 28. Each 12-byte record contains a little-endian 64-bit dequeue
timestamp, one received byte and three reserved zero bytes. Byte 508 is one
for the first sector of a segment and zero otherwise. Remaining padding is
zero and bytes 510–511 carry the sector CRC. Full batches flush immediately.
A partial batch flushes on stop or after 100 ms once storage can service it.

A session scans one sector per service pass and selects the first unused
sector. Each write checks that the destination is still unused, waits for
the card to finish programming, and confirms exact readback. The logger
stops at capacity without wrapping. Initialization has a one-second deadline,
a read has 150 ms, and a write has 300 ms. Scheduling can delay the task's
observation of a deadline. It deselects the card before reporting failure and
does not automatically retry a write with an uncertain outcome. That batch
counts as unconfirmed, even when a later scan finds the data. Pending queue
entries remain bounded and the producer continues to account for loss.

After a storage error, disable capture until the storage worker observes
OFF before requesting capture again. A new scan can recover an intact prefix
and append without replaying an ambiguous batch. Damaged or foreign sectors
stay protected. The status accessor exposes current storage state and
independently sampled saturated counters to firmware callers. It does not
add a USB report. Hot-swapping during a capture is unsupported.

Run `PYTHONDONTWRITEBYTECODE=1 sh firmware/tools/test_host.sh` for the
scripted SPI card, media and UART tests. Follow the
[offline native build procedure](m1-board-port.md) for the RP2040 target.
Hardware, card compatibility, sustainable capture rates, watchdog margin
under actual card stalls and electrical qualification remain open.
