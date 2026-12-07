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

The logger accepts only a dedicated raw card with an explicit capture marker.
It does not mount a filesystem, initialize media, migrate formats or accept a
generic card. LBA zero is read-only. The marker is checked with CRC-16/XMODEM
over bytes 0–509, with a little-endian CRC at 510–511. Initialization reads
the CSD and CID with wire CRC validation. CSD v2 supplies the number of
addressable 512-byte blocks. Region endpoints are computed in 64 bits and
checked against that size and the 32-bit command LBA range.

| Marker at bytes 0–15 | Data region | Log sectors |
| --- | --- | --- |
| `PICOSPECTRE-M4` then two zero bytes | LBA 1 and 1–4,096 sectors | Legacy `PSUART1` |
| `PICOSPECTRE-M4C` then a zero byte | Nonzero first LBA at byte 20 and 1–65,536 sectors | Compact `PSUART2` |

Both store the little-endian region length at byte 16. The markers select
distinct formats. A scan stops on an occupied sector that fails validation
for the selected format. It does not silently convert or overwrite old data.
An unused sector must contain only 0xff. Physical provisioning is outside
offline qualification.

Both log headers contain the eight-byte zero-padded sector magic, then
little-endian 32-bit LBA, record count, cumulative queue drops, UART error
events and storage records with uncertain persistence. A legacy sector holds
up to 40 records from byte 28, each with an eight-byte timestamp, one byte of
UART data and three zero bytes. A compact sector adds the definitely-not-
written counter at byte 28 and the absolute timestamp of the first byte at
byte 32. Records begin at byte 40. Each record contains a little-endian
16-bit delta from the previous timestamp and the UART byte. The first
delta is zero. Code 65535 is followed by an eight-byte absolute timestamp
and then the UART byte. It accommodates long gaps and resets in timestamp
order without truncation. Regular deltas can cross the timer low-word
rollover. There are up to 156 compact records, depending on escape density.
Both formats use a segment-start flag at byte 508, zero padding and a
sector CRC at bytes 510–511. A sector flushes when the next record will
not fit, when capture stops, or after a 100 ms staging interval.

Each service pass scans at most one sector. The scan stops on a foreign,
wrong-LBA, malformed, torn or bad-CRC sector and is capped at 120 seconds
per attempt. Each write checks that the destination is blank, verifies the
programming status, and confirms exact readback. The logger stops at
capacity without wrapping. Initialization has a one-second deadline,
a read 150 ms, and a write 300 ms. Scheduling can delay observation of a
deadline. The storage owner releases chip select on failure.

Transient I/O failures schedule up to three retries after 250 ms, 500 ms
and 1 s of backoff. The next attempt reinitializes and scans. A verified
write restores the retry budget. A different CID or region after the
current arm bound to a card requires explicit disable and re-arm.
Rejected media, an exhausted scan or retry budget, and a full region do
not retry automatically. Hot-swapping during capture remains unsupported.

Queue drops count entries never queued. UART error events count RX error
flags with unknown underlying wire loss. Storage counts each discarded
staged record once. Definitely-not-written means the blank check failed
or the writer established that no payload was attempted. After the writer
may have touched payload, a failed status or readback records unconfirmed
persistence, even if the subsequent scan finds intact data. A failed batch
is never replayed. Pending ring entries are preserved and can be appended
after a verified scan. All four counters saturate and are sampled independently.
The definitely-not-written counter is also stored in compact sectors. Legacy
layout and existing counter offsets remain compatible.

The deterministic [capture model](../firmware/tools/model_capture.py) assumes
6.5 ms per protected sector operation, including three SPI transfers,
programming and software overhead. Under this assumption, the compact
format sustains modeled 115200 8N1 line rate. At 4,096 sectors dense capacity
increases from 14.22 s to 55.47 s. At 65,536 sectors the dense upper bound
is 887.47 s. Sparse data flushes on age, so it will not fill each sector.
The model also demonstrates counted losses with recurring 30 ms stalls.
These figures depend on the assumptions and require physical measurement.

Run `PYTHONDONTWRITEBYTECODE=1 sh firmware/tools/test_host.sh` for the
scripted SPI card, media and UART tests. Follow the
[offline native build procedure](m1-board-port.md) for the RP2040 target.
Hardware, card compatibility, sustainable capture rates, watchdog margin
under actual card stalls and electrical qualification remain open.
