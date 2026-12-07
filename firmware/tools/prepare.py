#!/usr/bin/env python3
"""Prepare a pinned, compile-only GEEK source tree in a new directory.

No downloads, device access, build, or edits to dependency checkouts.
Python 3.12+ (tarfile data filter). The generated image must not be flashed.
"""
import argparse
import io
import json
from pathlib import Path
import re
import shutil
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
LOCK = json.loads((ROOT / "dependencies.json").read_text())


def git(repo, *args):
    return subprocess.check_output(["git", "-C", str(repo), *args])


def check_pin(repo, key):
    repo = repo.resolve(strict=True)
    if Path(git(repo, "rev-parse", "--show-toplevel").decode().strip()).resolve() != repo:
        raise ValueError(f"{key}: not an independent checkout root")
    head = git(repo, "rev-parse", "HEAD").decode().strip()
    if head != LOCK[key]["commit"]:
        raise ValueError(f"{key}: expected {LOCK[key]['commit']}, got {head}")
    if git(repo, "status", "--porcelain", "--untracked-files=all"):
        raise ValueError(f"{key}: checkout must be clean")
    return repo


def archive(repo, destination, key):
    data = git(repo, "archive", "--format=tar", LOCK[key]["commit"])
    destination.mkdir(parents=True, exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:") as tar:
        tar.extractall(destination, filter="data")


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"expected exactly one patch anchor: {old[:100]!r}")
    return text.replace(old, new, 1)


def patch(path, old, new):
    original = path.read_text(encoding="utf-8")
    path.write_text(replace_once(original, old, new), encoding="utf-8")


CDC_ACM_CAPABILITY = "CDC_FUNC_DESC_ABSTRACT_CONTROL_MANAGEMENT, 0x02,"
USB_RESET_MODES = {
    "PICO_USB_RESET_SUPPORT_RESET_TO_FLASH_BOOT": "0",
    "PICO_USB_RESET_SUPPORT_RESET_TO_BOOTSEL": "1",
}


def cdc_descriptor_template(header):
    """Specialize the pinned TinyUSB template without changing the SDK checkout."""
    match = re.search(r"^#define TUD_CDC_DESCRIPTOR\([^\n]+\n(?:[^\n]*\n)*?\n",
                      header, flags=re.MULTILINE)
    if not match:
        raise ValueError("pinned TinyUSB CDC template not found")
    template = match.group().rstrip()
    template = replace_once(template, "TUD_CDC_DESCRIPTOR(", "PICOSPECTRE_CDC_DESCRIPTOR(")
    template = replace_once(template, "support line request + send break",
                            "support line coding and serial state only")
    return replace_once(template, "CDC_FUNC_DESC_ABSTRACT_CONTROL_MANAGEMENT, 6,",
                        CDC_ACM_CAPABILITY)


def check_review_invariants(stage):
    """Check reviewed source forms. The linked artifact remains authoritative."""
    cmake = (stage / "CMakeLists.txt").read_text(encoding="utf-8")
    # Fail closed if either command is redefined, added or invoked a second time.
    for backend in ("uart", "usb"):
        name = f"pico_enable_stdio_{backend}"
        calls = re.findall(rf"\b{name}\s*\(([^)]*)\)", cmake, re.IGNORECASE)
        if len(calls) != 1 or calls[0].split() != ["debugprobe", "0"]:
            raise ValueError(f"stdio {backend} must have exactly one disabling call")
    default_uart = r"\bPICO_DEFAULT_UART(?:_TX_PIN|_RX_PIN)?\b"
    if re.search(default_uart, cmake):
        raise ValueError("CMake must not define a default stdio UART")
    reset_definitions = re.findall(
        r"^\s*target_compile_definitions\s*\(debugprobe\s+PRIVATE\b([^)]*)\)",
        cmake, re.MULTILINE | re.IGNORECASE)
    for macro, value in USB_RESET_MODES.items():
        definition = rf"^[ \t]*{macro}={value}[ \t]*$"
        if (len(re.findall(rf"\b{macro}\b", cmake)) != 1
                or not any(re.search(definition, block, re.MULTILINE)
                           for block in reset_definitions)):
            raise ValueError(f"USB reset requires exactly one {macro}={value}")
    board = (stage / "boards/picospectre_geek.h").read_text(encoding="utf-8")
    if re.search(r"^\s*#\s*define\s+" + default_uart, board, re.MULTILINE):
        raise ValueError("board must not declare a default stdio UART")
    main = (stage / "src/main.c").read_text(encoding="utf-8")
    if "void tud_umount_cb(void)" not in main or "tud_unmount_cb(" in main:
        raise ValueError("wrong TinyUSB unmount callback")
    if "static volatile const bool offline_only = true;" not in main:
        raise ValueError("offline guard missing")
    guarded_park = (
        r"int main\(void\)\s*\{\s*if \(offline_only \|\| watchdog_enable_caused_reboot\(\)\) "
        r"\{\s*ps_lcd_emergency_park\(\);\s*park\(\);\s*\}"
    )
    if not re.search(guarded_park, main):
        raise ValueError("offline and watchdog startup must request LCD emergency park")
    desc = (stage / "src/usb_descriptors.c").read_text(encoding="utf-8")
    if (desc.count(CDC_ACM_CAPABILITY) != 1
            or desc.count("PICOSPECTRE_CDC_DESCRIPTOR(ITF_NUM_CDC_COM,") != 1
            or desc.count("uint8_t const desc_configuration[]") != 1):
        raise ValueError("CDC ACM descriptor must advertise line coding only")


def prepare(upstream, sdk, output):
    upstream = check_pin(upstream, "debugprobe")
    sdk = check_pin(sdk, "pico_sdk")
    freertos = check_pin(upstream / "freertos", "freertos")
    check_pin(sdk / LOCK["tinyusb"]["path"], "tinyusb")
    output = output.absolute()
    if output.exists() or output.is_symlink():
        raise ValueError("output must be a new directory")
    output.parent.mkdir(parents=True, exist_ok=True)
    # All edits occur in staging; failed patch anchors never leave a usable tree.
    with tempfile.TemporaryDirectory(prefix=".picospectre-", dir=output.parent) as tmp:
        stage = Path(tmp) / "source"
        archive(upstream, stage, "debugprobe")
        archive(freertos, stage / "freertos", "freertos")
        (stage / "boards").mkdir()
        shutil.copyfile(ROOT / "boards/picospectre_geek.h",
                        stage / "boards/picospectre_geek.h")
        shutil.copyfile(ROOT / "overlay/board_picospectre_config.h",
                        stage / "include/board_picospectre_config.h")
        shutil.copyfile(ROOT / "overlay/clock_policy.h",
                        stage / "include/clock_policy.h")
        for name in ("lcd_dashboard.h", "lcd_spi1.h", "lcd_service.h",
                     "lcd_fault.h", "lcd_fault_rp2040.h", "uart_capture.h", "capture_sd_spi.h",
                     "instrumentation.h"):
            shutil.copyfile(ROOT / "overlay" / name, stage / "include" / name)
        for name in ("lcd_dashboard.c", "lcd_spi1.c", "lcd_spi1_rp2040.c",
                     "lcd_service.c", "lcd_service_rp2040.c", "uart_capture.c",
                     "capture_sd_spi.c", "capture_sd_rp2040.c", "instrumentation.c",
                     "instrumentation_rp2040.c", "instrumentation_input.pio"):
            shutil.copyfile(ROOT / "overlay" / name, stage / "src" / name)
        patch(stage / "CMakeLists.txt", "pico_add_extra_outputs(debugprobe)",
              "target_sources(debugprobe PRIVATE src/lcd_dashboard.c src/lcd_spi1.c "
              "src/lcd_spi1_rp2040.c src/lcd_service.c src/lcd_service_rp2040.c "
              "src/uart_capture.c src/capture_sd_spi.c src/capture_sd_rp2040.c "
              "src/instrumentation.c src/instrumentation_rp2040.c)\n"
              "pico_generate_pio_header(debugprobe ${CMAKE_CURRENT_LIST_DIR}/src/instrumentation_input.pio)\n"
              "target_link_libraries(debugprobe PRIVATE hardware_spi)\n"
              "set_source_files_properties(src/lcd_dashboard.c src/lcd_spi1.c "
              "src/lcd_spi1_rp2040.c src/lcd_service.c src/lcd_service_rp2040.c "
              "src/uart_capture.c src/capture_sd_spi.c src/capture_sd_rp2040.c "
              "src/instrumentation.c src/instrumentation_rp2040.c "
              'PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror;-fstack-usage")\n'
              "pico_add_extra_outputs(debugprobe)")
        patch(stage / "include/board_config.h",
              "#if defined(RASPBERRYPI_DEBUG_PROBE)",
              '#if defined(PICOSPECTRE_GEEK)\n#include "board_picospectre_config.h"\n#elif defined(RASPBERRYPI_DEBUG_PROBE)')
        patch(stage / "CMakeLists.txt",
              'set(PICO_BOARD debug_probe CACHE STRING "Board type")',
              'set(PICO_BOARD picospectre_geek CACHE STRING "Board type")\n'
              'if(NOT PICO_BOARD STREQUAL "picospectre_geek")\n'
              '    message(FATAL_ERROR "Only the Picospectre GEEK board is supported")\n'
              'endif()\n'
              'list(APPEND PICO_BOARD_HEADER_DIRS "${CMAKE_CURRENT_LIST_DIR}/boards")\n'
              'set(PICO_NO_PICOTOOL 1 CACHE BOOL "Offline build" FORCE)\n'
              'set(PICO_SDK_FETCH_FROM_GIT OFF CACHE BOOL "No fetch" FORCE)')
        # Build identity is deterministic and independent of enclosing Git tree.
        (stage / "get-version.sh").write_text(
            '#!/bin/sh\nset -eu\nmkdir -p generated/probe\n'
            'printf \'%s\\n\' \'#ifndef _PROBE_VERSION_H\' '
            '\'#define _PROBE_VERSION_H\' '
            '\'#define PROBE_VERSION "Picospectre-M1A-262f962"\' '
            '\'#endif\' > generated/probe/version.h\n', encoding="utf-8")
        # Offline-only identity: reserved invalid zero IDs, NOT a USB allocation.
        # USB initialization is prevented at runtime in this first board slice.
        patch(stage / "src/usb_descriptors.c", ".idVendor           = 0x2E8A, // Pi",
              ".idVendor           = 0x0000, // invalid: offline build only")
        patch(stage / "src/usb_descriptors.c", ".idProduct          = 0x000c, // CMSIS-DAP Debug Probe",
              ".idProduct          = 0x0000, // invalid: offline build only")
        patch(stage / "src/usb_descriptors.c", '"Raspberry Pi", // 1: Manufacturer',
              '"Picospectre", // 1: Manufacturer')
        # Step 5: replace main, preserving upstream notices and offline park.
        patch(stage / "src/main.c",
              "#include \"FreeRTOS.h\"\n#include \"task.h\"\n\n#include <pico/stdlib.h>\n#include <stdio.h>\n#include <string.h>\n\n#if PICO_SDK_VERSION_MAJOR >= 2\n#include \"bsp/board_api.h\"\n#else\n#include \"bsp/board.h\"\n#endif\n#include \"tusb.h\"\n\n#include \"probe_config.h\"\n#include \"probe.h\"\n#include \"cdc_uart.h\"\n#include \"autobaud.h\"\n#include \"get_serial.h\"\n#include \"tusb_edpt_handler.h\"\n#include \"DAP.h\"\n#include \"hardware/structs/usb.h\"\n\n// UART0 for debugprobe debug\n// UART1 for debugprobe to target device\n\nstatic uint8_t TxDataBuffer[CFG_TUD_HID_EP_BUFSIZE];\nstatic uint8_t RxDataBuffer[CFG_TUD_HID_EP_BUFSIZE];\n\n#define THREADED 1\n\n#define UART_TASK_PRIO (tskIDLE_PRIORITY + 3)\n#define TUD_TASK_PRIO  (tskIDLE_PRIORITY + 2)\n#define DAP_TASK_PRIO  (tskIDLE_PRIORITY + 1)\n\n#define AUTOBAUD_TASK_PRIO  (tskIDLE_PRIORITY + 1)\n\nTaskHandle_t dap_taskhandle, tud_taskhandle, mon_taskhandle;\n\nstatic int was_configured;\n\nvoid dev_mon(void *ptr)\n{\n    uint32_t sof[3];\n    int i = 0;\n    TickType_t wake;\n    wake = xTaskGetTickCount();\n    do {\n        /* ~5 SOF events per tick */\n        xTaskDelayUntil(&wake, 100);\n        if (tud_connected() && !tud_suspended()) {\n            sof[i++] = usb_hw->sof_rd & USB_SOF_RD_BITS;\n            i = i % 3;\n        } else {\n            for (i = 0; i < 3; i++)\n                sof[i] = 0;\n        }\n        if ((sof[0] | sof[1] | sof[2]) != 0) {\n            if ((sof[0] == sof[1]) && (sof[1] == sof[2])) {\n                probe_info(\"Watchdog timeout! Resetting USBD\\n\");\n                /* uh oh, signal disconnect (implicitly resets the controller) */\n                tud_deinit(0);\n                /* Make sure the port got the message */\n                xTaskDelayUntil(&wake, 1);\n                tud_init(0);\n            }\n        }\n    } while (1);\n}\n\nvoid tud_event_hook_cb(uint8_t rhport, uint32_t eventid, bool in_isr)\n{\n  (void) rhport;\n  (void) eventid;\n  BaseType_t blah;\n  if (in_isr) {\n    xTaskNotifyFromISR(tud_taskhandle, 0, 0, &blah);\n  } else {\n    xTaskNotify(tud_taskhandle, 0, 0);\n  }\n}\n\nvoid tud_unmount_cb(void);\n\nvoid usb_thread(void *ptr)\n{\n  uint32_t cmd;\n#ifdef PROBE_USB_CONNECTED_LED\n    gpio_init(PROBE_USB_CONNECTED_LED);\n    gpio_set_dir(PROBE_USB_CONNECTED_LED, GPIO_OUT);\n#endif\n    TickType_t wake;\n    wake = xTaskGetTickCount();\n    do {\n        tud_task();\n#ifdef PROBE_USB_CONNECTED_LED\n        if (!gpio_get(PROBE_USB_CONNECTED_LED) && tud_ready())\n            gpio_put(PROBE_USB_CONNECTED_LED, 1);\n        else\n            gpio_put(PROBE_USB_CONNECTED_LED, 0);\n#endif\n        // implied bus-reset detection\n        if (!tud_connected() && was_configured)\n            tud_unmount_cb();\n\n        // If suspended or disconnected, unconditional delay for 1ms (20 ticks)\n        if (tud_suspended() || !tud_connected())\n            xTaskDelayUntil(&wake, 20);\n        // Go to sleep if nothing to do\n        else if (!tud_task_event_ready())\n          xTaskNotifyWait(0, 0xFFFFFFFFu, &cmd, 1);\n\n    } while (1);\n}\n\n// Workaround API change in 0.13\n#if (TUSB_VERSION_MAJOR == 0) && (TUSB_VERSION_MINOR <= 12)\n#define tud_vendor_flush(x) ((void)0)\n#endif\n\nint main(void) {\n    // Declare pins in binary information\n    bi_decl_config();\n\n    board_init();\n    usb_serial_init();\n    cdc_uart_init();\n    tusb_init();\n    stdio_uart_init();\n\n    DAP_Setup();\n\n    probe_info(\"Welcome to debugprobe!\\n\");\n\n    if (THREADED) {\n        xTaskCreate(usb_thread, \"TUD\", configMINIMAL_STACK_SIZE, NULL, TUD_TASK_PRIO, &tud_taskhandle);\n#if (configNUMBER_OF_CORES > 1)\n        vTaskCoreAffinitySet(tud_taskhandle, (1 << 0));\n#endif\n#if PICO_RP2040\n        xTaskCreate(dev_mon, \"WDOG\", configMINIMAL_STACK_SIZE, NULL, TUD_TASK_PRIO, &mon_taskhandle);\n#if (configNUMBER_OF_CORES > 1)\n        vTaskCoreAffinitySet(mon_taskhandle, (1 << 0));\n#endif\n#endif\n        vTaskStartScheduler();\n    }\n\n    while (!THREADED) {\n        tud_task();\n        cdc_task();\n\n#if (PROBE_DEBUG_PROTOCOL == PROTO_DAP_V2)\n        if (tud_vendor_available()) {\n            uint32_t resp_len;\n            tud_vendor_read(RxDataBuffer, sizeof(RxDataBuffer));\n            resp_len = DAP_ProcessCommand(RxDataBuffer, TxDataBuffer);\n            tud_vendor_write(TxDataBuffer, resp_len);\n        }\n#endif\n    }\n\n    return 0;\n}\n\nuint16_t tud_hid_get_report_cb(uint8_t itf, uint8_t report_id, hid_report_type_t report_type, uint8_t* buffer, uint16_t reqlen)\n{\n  // TODO not Implemented\n  (void) itf;\n  (void) report_id;\n  (void) report_type;\n  (void) buffer;\n  (void) reqlen;\n\n  return 0;\n}\n\nvoid tud_hid_set_report_cb(uint8_t itf, uint8_t report_id, hid_report_type_t report_type, uint8_t const* RxDataBuffer, uint16_t bufsize)\n{\n  uint32_t response_size = TU_MIN(CFG_TUD_HID_EP_BUFSIZE, bufsize);\n\n  // This doesn't use multiple report and report ID\n  (void) itf;\n  (void) report_id;\n  (void) report_type;\n\n  DAP_ProcessCommand(RxDataBuffer, TxDataBuffer);\n\n  tud_hid_report(0, TxDataBuffer, response_size);\n}\n\n#if (PROBE_DEBUG_PROTOCOL == PROTO_DAP_V2)\nextern uint8_t const desc_ms_os_20[];\n\nbool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const * request)\n{\n  // nothing to with DATA & ACK stage\n  if (stage != CONTROL_STAGE_SETUP) return true;\n\n  switch (request->bmRequestType_bit.type)\n  {\n    case TUSB_REQ_TYPE_VENDOR:\n      switch (request->bRequest)\n      {\n        case 1:\n          if ( request->wIndex == 7 )\n          {\n            // Get Microsoft OS 2.0 compatible descriptor\n            uint16_t total_len;\n            memcpy(&total_len, desc_ms_os_20+8, 2);\n\n            return tud_control_xfer(rhport, request, (void*) desc_ms_os_20, total_len);\n          }else\n          {\n            return false;\n          }\n\n        default: break;\n      }\n    break;\n    default: break;\n  }\n\n  // stall unknown request\n  return false;\n}\n#endif\n\nvoid tud_suspend_cb(bool remote_wakeup_en)\n{\n  probe_info(\"Suspended\\n\");\n  /* Were we actually configured? If not, threads don't exist */\n  if (was_configured) {\n\t  vTaskSuspend(uart_taskhandle);\n\t  vTaskSuspend(dap_taskhandle);\n    if (autobaud_running)\n      autobaud_wait_stop();\n    vTaskSuspend(autobaud_taskhandle);\n  }\n  /* slow down clk_sys for power saving ? */\n}\n\nvoid tud_resume_cb(void)\n{\n  probe_info(\"Resumed\\n\");\n  if (was_configured) {\n    vTaskResume(uart_taskhandle);\n    vTaskResume(dap_taskhandle);\n    vTaskResume(autobaud_taskhandle);\n  }\n}\n\nvoid tud_unmount_cb(void)\n{\n  probe_info(\"Disconnected/reset\\n\");\n  vTaskSuspend(uart_taskhandle);\n  vTaskSuspend(dap_taskhandle);\n  vTaskDelete(uart_taskhandle);\n  vTaskDelete(dap_taskhandle);\n  if (autobaud_running)\n    autobaud_wait_stop();\n  vTaskSuspend(autobaud_taskhandle);\n  vTaskDelete(autobaud_taskhandle);\n  was_configured = 0;\n}\n\nvoid tud_mount_cb(void)\n{\n  probe_info(\"Connected, Configured: %d\\n\", !!was_configured);\n  if (!was_configured) {\n    /* UART needs to preempt USB as if we don't, characters get lost */\n    xTaskCreate(cdc_thread, \"UART\", configMINIMAL_STACK_SIZE, NULL, UART_TASK_PRIO, &uart_taskhandle);\n    /* Lowest priority thread is debug - need to shuffle buffers before we can toggle swd... */\n    xTaskCreate(dap_thread, \"DAP\", configMINIMAL_STACK_SIZE, NULL, DAP_TASK_PRIO, &dap_taskhandle);\n    /* Autobaud detection using PIO as a frequency counter */\n    xTaskCreate(autobaud_thread, \"ABR\", configMINIMAL_STACK_SIZE, NULL, AUTOBAUD_TASK_PRIO, &autobaud_taskhandle);\n#if(configNUMBER_OF_CORES > 1)\n    vTaskCoreAffinitySet(autobaud_taskhandle, (1 << 1));\n    vTaskCoreAffinitySet(dap_taskhandle, (1 << 1));\n    vTaskCoreAffinitySet(uart_taskhandle, (1 << 0));\n#endif\n    was_configured = 1;\n  }\n}\n\nvoid vApplicationTickHook (void)\n{\n};\n\nvoid vApplicationStackOverflowHook(TaskHandle_t Task, char *pcTaskName)\n{\n  panic(\"stack overflow (not the helpful kind) for %s\\n\", *pcTaskName);\n}\n\nvoid vApplicationMallocFailedHook(void)\n{\n  panic(\"Malloc Failed\\n\");\n};\n",
              (ROOT / "overlay/transport_main.c").read_text(encoding="utf-8"))
        # Step 4: replace CDC implementation, preserving upstream notices.
        shutil.copyfile(ROOT / "overlay/uart_policy.h",
                        stage / "include/uart_policy.h")
        patch(stage / "src/cdc_uart.c",
              "#include <pico/stdlib.h>\n#include \"FreeRTOS.h\"\n#include \"task.h\"\n#include \"tusb.h\"\n#include \"autobaud.h\"\n\n#include \"probe_config.h\"\n\nTaskHandle_t uart_taskhandle;\nTickType_t last_wake, interval = 100;\nvolatile TickType_t break_expiry;\nvolatile bool timed_break;\n\n/* Max 1 FIFO worth of data */\nstatic uint8_t tx_buf[32];\nstatic uint8_t rx_buf[32];\n// Actually s^-1 so 25ms\n#define DEBOUNCE_MS 40\nstatic uint debounce_ticks = 5;\n\n#ifdef PROBE_UART_TX_LED\nstatic volatile uint tx_led_debounce;\n#endif\n\n#ifdef PROBE_UART_RX_LED\nstatic uint rx_led_debounce;\n#endif\n\nstatic BaudInfo_t baud_info;\n\nvoid cdc_uart_init(void) {\n    gpio_set_function(PROBE_UART_TX, GPIO_FUNC_UART);\n    gpio_set_function(PROBE_UART_RX, GPIO_FUNC_UART);\n    gpio_set_pulls(PROBE_UART_TX, 1, 0);\n    gpio_set_pulls(PROBE_UART_RX, 1, 0);\n    uart_init(PROBE_UART_INTERFACE, PROBE_UART_BAUDRATE);\n\n#ifdef PROBE_UART_TX_LED\n    tx_led_debounce = 0;\n    gpio_init(PROBE_UART_TX_LED);\n    gpio_set_dir(PROBE_UART_TX_LED, GPIO_OUT);\n#endif\n#ifdef PROBE_UART_RX_LED\n    rx_led_debounce = 0;\n    gpio_init(PROBE_UART_RX_LED);\n    gpio_set_dir(PROBE_UART_RX_LED, GPIO_OUT);\n#endif\n\n#ifdef PROBE_UART_HWFC\n    /* HWFC implies that hardware flow control is implemented and the\n     * UART operates in \"full-duplex\" mode (See USB CDC PSTN120 6.3.12).\n     * Default to pulling in the active direction, so an unconnected CTS\n     * behaves the same as if CTS were not enabled. */\n    gpio_set_pulls(PROBE_UART_CTS, 0, 1);\n    gpio_set_function(PROBE_UART_RTS, GPIO_FUNC_UART);\n    gpio_set_function(PROBE_UART_CTS, GPIO_FUNC_UART);\n    uart_set_hw_flow(PROBE_UART_INTERFACE, true, true);\n#else\n#ifdef PROBE_UART_RTS\n    gpio_init(PROBE_UART_RTS);\n    gpio_set_dir(PROBE_UART_RTS, GPIO_OUT);\n    gpio_put(PROBE_UART_RTS, 1);\n#endif\n#endif\n\n#ifdef PROBE_UART_DTR\n    gpio_init(PROBE_UART_DTR);\n    gpio_set_dir(PROBE_UART_DTR, GPIO_OUT);\n    gpio_put(PROBE_UART_DTR, 1);\n#endif\n}\n\nbool cdc_task(void)\n{\n    static int was_connected = 0;\n    static uint cdc_tx_oe = 0;\n    uint rx_len = 0;\n    bool keep_alive = false;\n\n    // Consume uart fifo regardless even if not connected\n    while(uart_is_readable(PROBE_UART_INTERFACE) && (rx_len < sizeof(rx_buf))) {\n        rx_buf[rx_len++] = uart_getc(PROBE_UART_INTERFACE);\n    }\n\n    if (tud_cdc_connected()) {\n        was_connected = 1;\n        int written = 0;\n        /* Implicit overflow if we don't write all the bytes to the host.\n         * Also throw away bytes if we can't write... */\n        if (rx_len) {\n#ifdef PROBE_UART_RX_LED\n          gpio_put(PROBE_UART_RX_LED, 1);\n          rx_led_debounce = debounce_ticks;\n#endif\n          written = MIN(tud_cdc_write_available(), rx_len);\n          if (rx_len > written)\n              cdc_tx_oe++;\n\n          if (written > 0) {\n            tud_cdc_write(rx_buf, written);\n            tud_cdc_write_flush();\n          }\n        } else {\n#ifdef PROBE_UART_RX_LED\n          if (rx_led_debounce)\n            rx_led_debounce--;\n          else\n            gpio_put(PROBE_UART_RX_LED, 0);\n#endif\n        }\n\n      /* Reading from a firehose and writing to a FIFO. */\n      size_t watermark = MIN(tud_cdc_available(), sizeof(tx_buf));\n      if (watermark > 0) {\n        size_t tx_len;\n#ifdef PROBE_UART_TX_LED\n        gpio_put(PROBE_UART_TX_LED, 1);\n        tx_led_debounce = debounce_ticks;\n#endif\n        /* Batch up to half a FIFO of data - don't clog up on RX */\n        watermark = MIN(watermark, 16);\n        tx_len = tud_cdc_read(tx_buf, watermark);\n        uart_write_blocking(PROBE_UART_INTERFACE, tx_buf, tx_len);\n      } else {\n#ifdef PROBE_UART_TX_LED\n          if (tx_led_debounce)\n            tx_led_debounce--;\n          else\n            gpio_put(PROBE_UART_TX_LED, 0);\n#endif\n      }\n      /* Pending break handling */\n      if (timed_break) {\n        if (((int)break_expiry - (int)xTaskGetTickCount()) < 0) {\n          timed_break = false;\n          uart_set_break(PROBE_UART_INTERFACE, false);\n#ifdef PROBE_UART_TX_LED\n          tx_led_debounce = 0;\n#endif\n        } else {\n          keep_alive = true;\n        }\n      }\n    } else if (was_connected) {\n      tud_cdc_write_clear();\n      uart_set_break(PROBE_UART_INTERFACE, false);\n      timed_break = false;\n      was_connected = 0;\n#ifdef PROBE_UART_TX_LED\n      tx_led_debounce = 0;\n#endif\n      cdc_tx_oe = 0;\n    }\n    return keep_alive;\n}\n\nvoid cdc_uart_set_baudrate(uint32_t baudrate) {\n  /* Set the tick thread interval to the amount of time it takes to\n   * fill up half a FIFO. Millis is too coarse for integer divide.\n   */\n  uint32_t micros = (1000 * 1000 * 16 * 10) / MAX(baudrate, 1);\n  interval = MAX(1, micros / ((1000 * 1000) / configTICK_RATE_HZ));\n  debounce_ticks = MAX(1, configTICK_RATE_HZ / (interval * DEBOUNCE_MS));\n  probe_info(\"New baud rate %ld micros %ld interval %lu\\n\",\n              baudrate, micros, interval);\n  uart_deinit(PROBE_UART_INTERFACE);\n  tud_cdc_write_clear();\n  tud_cdc_read_flush();\n\n  uart_init(PROBE_UART_INTERFACE, baudrate);\n}\n\nvoid cdc_thread(void *ptr)\n{\n  BaseType_t delayed;\n  last_wake = xTaskGetTickCount();\n  bool keep_alive;\n  /* Threaded with a polling interval that scales according to linerate */\n  while (1) {\n    keep_alive = cdc_task();\n    if (!keep_alive) {\n      delayed = xTaskDelayUntil(&last_wake, interval);\n      if (delayed == pdFALSE)\n        last_wake = xTaskGetTickCount();\n      if (autobaud_running) {\n        // Receive baud information from autobaud thread\n        if (xQueueReceive(baudQueue, &baud_info, 0) == pdTRUE) {\n          cdc_uart_set_baudrate(baud_info.baud);\n          // Assume 8N1\n          uart_set_format(PROBE_UART_INTERFACE, 8, 1, UART_PARITY_NONE);\n        }\n      }\n    }\n  }\n}\n\nvoid tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const* line_coding)\n{\n  if (line_coding->bit_rate == MAGIC_BAUD) {\n    if (!autobaud_running)\n      autobaud_start();\n    return;\n  }\n  else if (autobaud_running) {\n    autobaud_wait_stop();\n  }\n  uart_parity_t parity;\n  uint data_bits, stop_bits;\n\n  /* Modifying state, so park the thread before changing it. */\n  if (tud_cdc_connected())\n    vTaskSuspend(uart_taskhandle);\n\n  cdc_uart_set_baudrate(line_coding->bit_rate);\n\n  switch (line_coding->parity) {\n  case CDC_LINE_CODING_PARITY_ODD:\n    parity = UART_PARITY_ODD;\n    break;\n  case CDC_LINE_CODING_PARITY_EVEN:\n    parity = UART_PARITY_EVEN;\n    break;\n  default:\n    probe_info(\"invalid parity setting %u\\n\", line_coding->parity);\n    /* fallthrough */\n  case CDC_LINE_CODING_PARITY_NONE:\n    parity = UART_PARITY_NONE;\n    break;\n  }\n\n  switch (line_coding->data_bits) {\n  case 5:\n  case 6:\n  case 7:\n  case 8:\n    data_bits = line_coding->data_bits;\n    break;\n  default:\n    probe_info(\"invalid data bits setting: %u\\n\", line_coding->data_bits);\n    data_bits = 8;\n    break;\n  }\n\n  /* The PL011 only supports 1 or 2 stop bits. 1.5 stop bits is translated to 2,\n   * which is safer than the alternative. */\n  switch (line_coding->stop_bits) {\n  case CDC_LINE_CONDING_STOP_BITS_1_5:\n  case CDC_LINE_CONDING_STOP_BITS_2:\n    stop_bits = 2;\n  break;\n  default:\n    probe_info(\"invalid stop bits setting: %u\\n\", line_coding->stop_bits);\n    /* fallthrough */\n  case CDC_LINE_CONDING_STOP_BITS_1:\n    stop_bits = 1;\n  break;\n  }\n\n  uart_set_format(PROBE_UART_INTERFACE, data_bits, stop_bits, parity);\n  /* Windows likes to arbitrarily set/get line coding after dtr/rts changes, so\n   * don't resume if we shouldn't */\n  if(tud_cdc_connected())\n    vTaskResume(uart_taskhandle);\n}\n\nvoid tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)\n{\n#ifdef PROBE_UART_RTS\n  gpio_put(PROBE_UART_RTS, !rts);\n#endif\n#ifdef PROBE_UART_DTR\n  gpio_put(PROBE_UART_DTR, !dtr);\n#endif\n\n  /* CDC drivers use linestate as a bodge to activate/deactivate the interface.\n   * Resume our UART polling on activate, stop on deactivate */\n  if (!dtr) {\n    vTaskSuspend(uart_taskhandle);\n#ifdef PROBE_UART_RX_LED\n    gpio_put(PROBE_UART_RX_LED, 0);\n    rx_led_debounce = 0;\n#endif\n#ifdef PROBE_UART_TX_LED\n    gpio_put(PROBE_UART_TX_LED, 0);\n    tx_led_debounce = 0;\n#endif\n  } else\n    vTaskResume(uart_taskhandle);\n}\n\nvoid tud_cdc_send_break_cb(uint8_t itf, uint16_t wValue) {\n  switch(wValue) {\n    case 0:\n    uart_set_break(PROBE_UART_INTERFACE, false);\n    timed_break = false;\n#ifdef PROBE_UART_TX_LED\n    tx_led_debounce = 0;\n#endif\n    break;\n    case 0xffff:\n    uart_set_break(PROBE_UART_INTERFACE, true);\n    timed_break = false;\n#ifdef PROBE_UART_TX_LED\n    gpio_put(PROBE_UART_TX_LED, 1);\n    tx_led_debounce = 1 << 30;\n#endif\n    break;\n    default:\n    uart_set_break(PROBE_UART_INTERFACE, true);\n    timed_break = true;\n#ifdef PROBE_UART_TX_LED\n    gpio_put(PROBE_UART_TX_LED, 1);\n    tx_led_debounce = 1 << 30;\n#endif\n    break_expiry = xTaskGetTickCount() + (wValue * (configTICK_RATE_HZ / 1000));\n    break;\n  }\n}\n",
              (ROOT / "overlay/cdc_bridge.c").read_text(encoding="utf-8"))
        patch(stage / "src/cdc_uart.h", "bool cdc_task(void);",
              "bool cdc_task(void);\nvoid picospectre_cdc_session_reset(void);")
        # Apply direct Hz clock integration to pinned upstream.
        patch(stage / "src/probe.c",
              "#include \"probe.h\"",
              "#include \"probe.h\"\n#include \"clock_policy.h\"")
        patch(stage / "src/probe.c",
              "void probe_set_swclk_freq(uint freq_khz) {\n        uint clk_sys_freq_khz = clock_get_hz(clk_sys) / 1000;\n        probe_info(\"Set swclk freq %dKHz sysclk %dkHz\\n\", freq_khz, clk_sys_freq_khz);\n        // Round up (otherwise fast swclks get faster)\n        uint32_t divider = (((clk_sys_freq_khz + freq_khz - 1)/ freq_khz) + 3) / 4;\n        if (divider == 0)\n            divider = 1;\n        if (divider > 65535)\n            divider = 65535;\n\n        pio_sm_set_clkdiv_int_frac(pio0, PROBE_SM, divider, 0);\n}\n",
              "/* One owner: the DAP worker. Retain requested Hz while disconnected.\n * The fixed system clock is a prerequisite; no runtime clock scaling. */\nstatic uint32_t requested_swclk_hz = 1000000u;\nstatic uint16_t swclk_divider;\nstatic void probe_wait_idle(void);\n\nbool probe_set_swclk_hz(uint32_t hz) {\n    uint16_t div;\n    if (!picospectre_clock_divider(clock_get_hz(clk_sys), hz, &div))\n        return false;\n    if (probe.initted && div != swclk_divider) {\n        /* Drain queued commands before changing their timing. */\n        probe_wait_idle();\n        pio_sm_set_clkdiv_int_frac(pio0, PROBE_SM, div, 0);\n        swclk_divider = div;\n    }\n    requested_swclk_hz = hz;\n    return true;\n}\n\nuint32_t probe_get_swclk_hz(void) {\n    return probe.initted && swclk_divider\n        ? clock_get_hz(clk_sys) / (4u * swclk_divider) : 0u;\n}\n")
        patch(stage / "src/probe.c",
              "        // Set up divisor\n        probe_set_swclk_freq(1000);",
              "        // Apply the last accepted request, including one made before Connect.\n        uint16_t div;\n        if (!picospectre_clock_divider(clock_get_hz(clk_sys),\n                                      requested_swclk_hz, &div)) {\n            pio_remove_program(pio0, &probe_program, probe.offset);\n            probe_gpio_deinit();\n            return;\n        }\n        pio_sm_set_clkdiv_int_frac(pio0, PROBE_SM, div, 0);\n        swclk_divider = div;")
        patch(stage / "src/probe.h",
              "void probe_set_swclk_freq(uint freq_khz);",
              "bool probe_set_swclk_hz(uint32_t hz);\nuint32_t probe_get_swclk_hz(void);")
        patch(stage / "src/probe.c", "uint32_t probe_get_swclk_hz(void) {",
              "/* DAP owner only. Publish the accepted request, not the estimate. */\n"
              "uint32_t probe_requested_swclk_hz(void) { return requested_swclk_hz; }\n\n"
              "uint32_t probe_get_swclk_hz(void) {")
        patch(stage / "src/probe.h", "uint32_t probe_get_swclk_hz(void);",
              "uint32_t probe_get_swclk_hz(void);\nuint32_t probe_requested_swclk_hz(void);")
        patch(stage / "src/sw_dp_pio.c",
              "/* Slight hack - we're not bitbashing so we need to set baudrate off the DAP's delay cycles.\n * Ideally we don't want calls to udiv everywhere... */\n#define MAKE_KHZ(x) (CPU_CLOCK / (2000 * ((x) + 1)))\nvolatile uint32_t cached_delay = 0;\n\n",
              "/* Clock is set directly in Hz by DAP_SWJ_Clock. */\n\n")
        patch(stage / "include/DAP_config.h",
              "extern volatile uint32_t cached_delay;\n__STATIC_INLINE void PORT_SWD_SETUP (void) {\n  probe_init();\n  cached_delay = 0;\n}",
              "__STATIC_INLINE void PORT_SWD_SETUP (void) {\n  probe_init();\n}")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "static uint32_t DAP_SWJ_Clock(const uint8_t *request, uint8_t *response) {\n#if ((DAP_SWD != 0) || (DAP_JTAG != 0))\n  uint32_t clock;\n  uint32_t delay;\n\n  clock = (uint32_t)(*(request+0) <<  0) |\n          (uint32_t)(*(request+1) <<  8) |\n          (uint32_t)(*(request+2) << 16) |\n          (uint32_t)(*(request+3) << 24);\n\n  if (clock == 0U) {\n    *response = DAP_ERROR;\n    return ((4U << 16) | 1U);\n  }\n\n  if (clock >= MAX_SWJ_CLOCK(DELAY_FAST_CYCLES)) {\n    DAP_Data.fast_clock  = 1U;\n    DAP_Data.clock_delay = 1U;\n  } else {\n    DAP_Data.fast_clock  = 0U;\n\n    delay = ((CPU_CLOCK/2U) + (clock - 1U)) / clock;\n    if (delay > IO_PORT_WRITE_CYCLES) {\n      delay -= IO_PORT_WRITE_CYCLES;\n      delay  = (delay + (DELAY_SLOW_CYCLES - 1U)) / DELAY_SLOW_CYCLES;\n    } else {\n      delay  = 1U;\n    }\n\n    DAP_Data.clock_delay = delay;\n  }\n\n  *response = DAP_OK;\n#else\n  *response = DAP_ERROR;\n#endif\n\n  return ((4U << 16) | 1U);\n}\n\n\n",
              "static uint32_t DAP_SWJ_Clock(const uint8_t *request, uint8_t *response) {\n  uint32_t clock = (uint32_t)request[0] |\n                   ((uint32_t)request[1] << 8) |\n                   ((uint32_t)request[2] << 16) |\n                   ((uint32_t)request[3] << 24);\n  *response = probe_set_swclk_hz(clock) ? DAP_OK : DAP_ERROR;\n  return ((4U << 16) | 1U);\n}\n\n\n")
        path = stage / "src/sw_dp_pio.c"
        text = path.read_text(encoding="utf-8")
        old = "  if (DAP_Data.clock_delay != cached_delay) {\n    probe_set_swclk_freq(MAKE_KHZ(DAP_Data.clock_delay));\n    cached_delay = DAP_Data.clock_delay;\n  }\n"
        if text.count(old) != 3:
            raise ValueError("expected three legacy clock cache sites")
        path.write_text(text.replace(old, ""), encoding="utf-8")
        # M1B step 2: bounded synchronous PIO transactions.
        shutil.copyfile(ROOT / "overlay/pio_wait_policy.h",
                        stage / "include/pio_wait_policy.h")
        patch(stage / "src/probe.c",
              "#include \"clock_policy.h\"",
              "#include \"clock_policy.h\"\n#include \"pio_wait_policy.h\"")
        patch(stage / "src/probe.c",
              "static void probe_wait_idle(void);",
              "static bool probe_wait_idle(void);")
        patch(stage / "src/probe.c",
              "        probe_wait_idle();\n        pio_sm_set_clkdiv_int_frac",
              "        if (!probe_wait_idle()) return false;\n        pio_sm_set_clkdiv_int_frac")
        patch(stage / "src/probe.c",
              "void probe_write_bits(uint bit_count, uint32_t data_byte) {\n    DEBUG_PINS_SET(probe_timing, DBG_PIN_WRITE);\n    pio_sm_put_blocking(pio0, PROBE_SM, fmt_probe_command(bit_count, true, CMD_WRITE));\n    pio_sm_put_blocking(pio0, PROBE_SM, data_byte);\n    probe_dump(\"Write %d bits 0x%x\\n\", bit_count, data_byte);\n    // Return immediately so we can cue up the next command whilst this one runs\n    DEBUG_PINS_CLR(probe_timing, DBG_PIN_WRITE);\n}\n\nvoid probe_hiz_clocks(uint bit_count) {\n    pio_sm_put_blocking(pio0, PROBE_SM, fmt_probe_command(bit_count, false, CMD_TURNAROUND));\n    pio_sm_put_blocking(pio0, PROBE_SM, 0);\n}\n\nuint32_t probe_read_bits(uint bit_count) {\n    DEBUG_PINS_SET(probe_timing, DBG_PIN_READ);\n    pio_sm_put_blocking(pio0, PROBE_SM, fmt_probe_command(bit_count, false, CMD_READ));\n    uint32_t data = pio_sm_get_blocking(pio0, PROBE_SM);\n    uint32_t data_shifted = data;\n    if (bit_count < 32) {\n        data_shifted = data >> (32 - bit_count);\n    }\n\n    probe_dump(\"Read %d bits 0x%x (shifted 0x%x)\\n\", bit_count, data, data_shifted);\n    DEBUG_PINS_CLR(probe_timing, DBG_PIN_READ);\n    return data_shifted;\n}\n\nstatic void probe_wait_idle() {\n    pio0->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + PROBE_SM);\n    while (!(pio0->fdebug & (1u << (PIO_FDEBUG_TXSTALL_LSB + PROBE_SM))))\n        ;\n}\n\nvoid probe_read_mode(void) {\n    pio_sm_put_blocking(pio0, PROBE_SM, fmt_probe_command(0, false, CMD_SKIP));\n    probe_wait_idle();\n}\n\nvoid probe_write_mode(void) {\n    pio_sm_put_blocking(pio0, PROBE_SM, fmt_probe_command(0, true, CMD_SKIP));\n    probe_wait_idle();\n}\n\n",
              "/* Synchronous command boundary: PIO IRQ flag 0 is reserved for completion.\n * No IRQ handler is installed. Only the DAP owner touches this state machine. */\nstatic bool fault_latched;\nstatic bool ready;\nstatic void probe_release(void) {\n    if (probe.initted) {\n        pio_sm_set_enabled(pio0, PROBE_SM, false);\n        pio_sm_clear_fifos(pio0, PROBE_SM);\n        pio_interrupt_clear(pio0, 0);\n        pio_remove_program(pio0, &probe_program, probe.offset);\n        probe.initted = 0;\n    }\n    /* Disconnect the pads even when initialization failed. */\n    gpio_init(PROBE_PIN_SWCLK);\n    gpio_init(PROBE_PIN_SWDIO);\n    gpio_disable_pulls(PROBE_PIN_SWCLK);\n    gpio_disable_pulls(PROBE_PIN_SWDIO);\n    ready = false;\n}\nvoid probe_cancel(void) {\n    fault_latched = true;\n    probe_release();\n}\nbool probe_healthy(void) {\n    return probe.initted && !fault_latched;\n}\nstatic bool wait_condition(unsigned kind, uint64_t start) {\n    for (;;) {\n        if (!probe_healthy()) return false;\n        if (picospectre_wait_expired(start, time_us_64())) {\n            probe_cancel();\n            return false;\n        }\n        if ((kind == 0 && !pio_sm_is_tx_fifo_full(pio0, PROBE_SM)) ||\n            (kind == 1 && !pio_sm_is_rx_fifo_empty(pio0, PROBE_SM)) ||\n            (kind == 2 && pio_interrupt_get(pio0, 0))) return true;\n        tight_loop_contents();\n    }\n}\nstatic bool probe_wait_idle(void) {\n    if (!probe_healthy()) return false;\n    if (ready) return true;\n    if (!wait_condition(2, time_us_64())) return false;\n    ready = true;\n    return true;\n}\nstatic bool put_word(uint32_t word, uint64_t start) {\n    if (!wait_condition(0, start)) return false;\n    pio_sm_put(pio0, PROBE_SM, word);\n    return true;\n}\nstatic bool command(uint count, bool output, probe_pio_command_t cmd,\n                    bool has_data, uint32_t data, uint32_t *rx) {\n    if (!probe_healthy()) return false;\n    if (!picospectre_bit_count_valid(count, cmd == CMD_SKIP)) {\n        probe_cancel();\n        return false;\n    }\n    if (!probe_wait_idle()) return false;\n    uint64_t start = time_us_64();\n    pio_interrupt_clear(pio0, 0);\n    ready = false;\n    if (!put_word(fmt_probe_command(count, output, cmd), start)) return false;\n    if (has_data && !put_word(data, start)) return false;\n    if (rx) {\n        if (!wait_condition(1, start)) return false;\n        *rx = pio_sm_get(pio0, PROBE_SM);\n    }\n    if (!wait_condition(2, start)) return false;\n    ready = true;\n    return true;\n}\nvoid probe_write_bits(uint count, uint32_t data) {\n    (void)command(count, true, CMD_WRITE, true, data, NULL);\n}\nvoid probe_hiz_clocks(uint count) {\n    (void)command(count, false, CMD_TURNAROUND, true, 0, NULL);\n}\nuint32_t probe_read_bits(uint count) {\n    uint32_t data = 0;\n    if (!command(count, false, CMD_READ, false, 0, &data)) return 0;\n    return count < 32 ? data >> (32 - count) : data;\n}\nvoid probe_read_mode(void) {\n    (void)command(0, false, CMD_SKIP, false, 0, NULL);\n}\nvoid probe_write_mode(void) {\n    (void)command(0, true, CMD_SKIP, false, 0, NULL);\n}\n\n")
        patch(stage / "src/probe.c",
              "    if (!probe.initted) {\n        probe_gpio_init();",
              "    if (!probe.initted) {\n        fault_latched = false;\n        ready = false;\n        pio_interrupt_clear(pio0, 0);\n        if (!pio_can_add_program(pio0, &probe_program)) {\n            probe_cancel();\n            return;\n        }\n        probe_gpio_init();")
        patch(stage / "src/probe.c",
              "        probe.initted = 1;\n",
              "        probe.initted = 1;\n        (void)probe_wait_idle();\n")
        patch(stage / "src/probe.c",
              "void probe_deinit(void)\n{\n  if (probe.initted) {\n    probe_read_mode();\n    pio_sm_set_enabled(pio0, PROBE_SM, 0);\n    pio_remove_program(pio0, &probe_program, probe.offset);\n\n    probe_assert_reset(1);\t// de-assert nRESET\n    probe_gpio_deinit();\n    probe.initted = 0;\n  }\n}\n",
              "void probe_deinit(void)\n{\n    probe_release();\n}\n")
        patch(stage / "src/probe.pio",
              "public get_next_cmd:\n    pull",
              "public get_next_cmd:\n    irq set 0                    ; completion, then await next command\n    pull")
        patch(stage / "src/probe.c",
              "            probe_gpio_deinit();\n            return;",
              "            probe_cancel();\n            return;")
        patch(stage / "src/probe.h",
              "void probe_deinit(void);",
              "void probe_deinit(void);\nvoid probe_cancel(void); /* DAP owner only */\nbool probe_healthy(void);")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "      PORT_SWD_SETUP();\n      break;",
              "      PORT_SWD_SETUP();\n      if (!probe_healthy()) {\n        DAP_Data.debug_port = DAP_PORT_DISABLED;\n        port = DAP_PORT_DISABLED;\n      }\n      break;")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "  SWJ_Sequence(count, request);\n  *response = DAP_OK;",
              "  SWJ_Sequence(count, request);\n  *response = probe_healthy() ? DAP_OK : DAP_ERROR;")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "  uint32_t sequence_info;\n  uint32_t sequence_count;\n  uint32_t request_count;\n  uint32_t response_count;\n  uint32_t count;\n\n#if (DAP_SWD != 0)",
              "  uint8_t *status = response;\n  uint32_t sequence_info;\n  uint32_t sequence_count;\n  uint32_t request_count;\n  uint32_t response_count;\n  uint32_t count;\n\n#if (DAP_SWD != 0)")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "  return ((request_count << 16) | response_count);\n}\n\n\n// Process JTAG Sequence",
              "  if (!probe_healthy()) *status = DAP_ERROR;\n  return ((request_count << 16) | response_count);\n}\n\n\n// Process JTAG Sequence")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "  SWD_Transfer(DP_ABORT, &data);\n\n  *response = DAP_OK;",
              "  *response = SWD_Transfer(DP_ABORT, &data) == DAP_TRANSFER_OK\n      ? DAP_OK : DAP_ERROR;")
        patch(stage / "src/sw_dp_pio.c",
              "  probe_debug(\"SWD_transfer\\n\");",
              "  if (!probe_healthy()) return DAP_TRANSFER_ERROR;\n  probe_debug(\"SWD_transfer\\n\");")
        path = stage / "src/sw_dp_pio.c"
        text = path.read_text(encoding="utf-8")
        old = "return ((uint8_t)ack);"
        if text.count(old) != 3:
            raise ValueError("expected three SWD ACK exits")
        path.write_text(text.replace(old, "return probe_healthy() ? (uint8_t)ack : DAP_TRANSFER_ERROR;"), encoding="utf-8")
        # Step 3: preserve upstream license and driver registration.
        shutil.copyfile(ROOT / "overlay/dap_diagnostics.h",
                        stage / "include/dap_diagnostics.h")
        shutil.copyfile(ROOT / "overlay/dap_packet_policy.h",
                        stage / "include/dap_packet_policy.h")
        patch(stage / "src/tusb_edpt_handler.c",
              "#include \"tusb_edpt_handler.h\"\n#include \"DAP.h\"\n#include \"semphr.h\"\n\n\nstatic uint8_t itf_num;\nstatic uint8_t _rhport;\n\n\nstatic uint8_t _out_ep_addr;\nstatic uint8_t _in_ep_addr;\n\nstatic buffer_t USBRequestBuffer;\nstatic buffer_t USBResponseBuffer;\n\nstatic SemaphoreHandle_t edpt_spoon;\n\n#define WR_IDX(x) (x.wptr % DAP_PACKET_COUNT)\n#define RD_IDX(x) (x.rptr % DAP_PACKET_COUNT)\n\n#define WR_SLOT_PTR(x) &(x.data[WR_IDX(x)][0])\n#define RD_SLOT_PTR(x) &(x.data[RD_IDX(x)][0])\n\nbool buffer_full(buffer_t *buffer)\n{\n\treturn (buffer->wptr + 1) % DAP_PACKET_COUNT == buffer->rptr % DAP_PACKET_COUNT;\n}\n\nbool buffer_empty(buffer_t *buffer)\n{\n\treturn buffer->wptr == buffer->rptr;\n}\n\n// Defer setup to .reset() / .open()\nvoid dap_edpt_init(void) {\n\tedpt_spoon = xSemaphoreCreateMutex();\n\txSemaphoreGive(edpt_spoon);\n}\n\n// This only gets called if the SOF watchdog times out\nbool dap_edpt_deinit(void)\n{\n\tif (edpt_spoon != NULL)\n\t\tvSemaphoreDelete(edpt_spoon);\n\tedpt_spoon = NULL;\n\treturn true;\n}\n\nvoid dap_edpt_reset(uint8_t __unused rhport)\n{\n\tprobe_info(\"dap_edpt_reset\\n\");\n\tmemset(&USBRequestBuffer, 0, sizeof(USBRequestBuffer));\n\tmemset(&USBResponseBuffer, 0, sizeof(USBResponseBuffer));\n\n\t//  Initialise circular buffer indices\n\tUSBResponseBuffer.wptr = 0;\n\tUSBResponseBuffer.rptr = 0;\n\tUSBRequestBuffer.wptr = 0;\n\tUSBRequestBuffer.rptr = 0;\n\n\t// Initialse full/empty flags\n\tUSBResponseBuffer.wasFull = false;\n\tUSBResponseBuffer.wasEmpty = true;\n\tUSBRequestBuffer.wasFull = false;\n\tUSBRequestBuffer.wasEmpty = true;\n\t// Linux resets us twice in succession\n\n\titf_num = 0;\n}\n\nchar * dap_cmd_string[] = {\n\t[ID_DAP_Info               ] = \"DAP_Info\",\n\t[ID_DAP_HostStatus         ] = \"DAP_HostStatus\",\n\t[ID_DAP_Connect            ] = \"DAP_Connect\",\n\t[ID_DAP_Disconnect         ] = \"DAP_Disconnect\",\n\t[ID_DAP_TransferConfigure  ] = \"DAP_TransferConfigure\",\n\t[ID_DAP_Transfer           ] = \"DAP_Transfer\",\n\t[ID_DAP_TransferBlock      ] = \"DAP_TransferBlock\",\n\t[ID_DAP_TransferAbort      ] = \"DAP_TransferAbort\",\n\t[ID_DAP_WriteABORT         ] = \"DAP_WriteABORT\",\n\t[ID_DAP_Delay              ] = \"DAP_Delay\",\n\t[ID_DAP_ResetTarget        ] = \"DAP_ResetTarget\",\n\t[ID_DAP_SWJ_Pins           ] = \"DAP_SWJ_Pins\",\n\t[ID_DAP_SWJ_Clock          ] = \"DAP_SWJ_Clock\",\n\t[ID_DAP_SWJ_Sequence       ] = \"DAP_SWJ_Sequence\",\n\t[ID_DAP_SWD_Configure      ] = \"DAP_SWD_Configure\",\n\t[ID_DAP_SWD_Sequence       ] = \"DAP_SWD_Sequence\",\n\t[ID_DAP_JTAG_Sequence      ] = \"DAP_JTAG_Sequence\",\n\t[ID_DAP_JTAG_Configure     ] = \"DAP_JTAG_Configure\",\n\t[ID_DAP_JTAG_IDCODE        ] = \"DAP_JTAG_IDCODE\",\n\t[ID_DAP_SWO_Transport      ] = \"DAP_SWO_Transport\",\n\t[ID_DAP_SWO_Mode           ] = \"DAP_SWO_Mode\",\n\t[ID_DAP_SWO_Baudrate       ] = \"DAP_SWO_Baudrate\",\n\t[ID_DAP_SWO_Control        ] = \"DAP_SWO_Control\",\n\t[ID_DAP_SWO_Status         ] = \"DAP_SWO_Status\",\n\t[ID_DAP_SWO_ExtendedStatus ] = \"DAP_SWO_ExtendedStatus\",\n\t[ID_DAP_SWO_Data           ] = \"DAP_SWO_Data\",\n\t[ID_DAP_QueueCommands      ] = \"DAP_QueueCommands\",\n\t[ID_DAP_ExecuteCommands    ] = \"DAP_ExecuteCommands\",\n};\n\n\nuint16_t dap_edpt_open(uint8_t __unused rhport, tusb_desc_interface_t const *itf_desc, uint16_t max_len)\n{\n\t// This has an *implicit return* if fails. .open() is called for each interface on the device on usb SET_CONFIGURATION(nr)\n\tTU_VERIFY(TUSB_CLASS_VENDOR_SPECIFIC == itf_desc->bInterfaceClass &&\n\t\t\tDAP_INTERFACE_SUBCLASS == itf_desc->bInterfaceSubClass &&\n\t\t\tDAP_INTERFACE_PROTOCOL == itf_desc->bInterfaceProtocol, 0);\n\n\tuint16_t const drv_len = sizeof(tusb_desc_interface_t) + (itf_desc->bNumEndpoints * sizeof(tusb_desc_endpoint_t));\n\tTU_VERIFY(max_len >= drv_len, 0);\n\titf_num = itf_desc->bInterfaceNumber;\n\n\t// Initialising the OUT endpoint\n\n\ttusb_desc_endpoint_t *edpt_desc = (tusb_desc_endpoint_t *) (itf_desc + 1);\n\tuint8_t ep_addr = edpt_desc->bEndpointAddress;\n\n\t_out_ep_addr = ep_addr;\n\n\t// The OUT endpoint requires a call to usbd_edpt_xfer to initialise the endpoint, giving tinyUSB a buffer to consume when a transfer occurs at the endpoint\n\tusbd_edpt_open(rhport, edpt_desc);\n\tusbd_edpt_xfer(rhport, ep_addr, WR_SLOT_PTR(USBRequestBuffer), DAP_PACKET_SIZE);\n\n\t// Initiliasing the IN endpoint\n\n\tedpt_desc++;\n\tep_addr = edpt_desc->bEndpointAddress;\n\n\t_in_ep_addr = ep_addr;\n\n\t// The IN endpoint doesn't need a transfer to initialise it, as this will be done by the main loop of dap_thread\n\tusbd_edpt_open(rhport, edpt_desc);\n\n\t// Spawn DAP thread?\n\n\treturn drv_len;\n\n}\n\nbool dap_edpt_control_xfer_cb(uint8_t __unused rhport, uint8_t stage, tusb_control_request_t const *request)\n{\n\treturn false;\n}\n\n// Manage USBResponseBuffer (request) write and USBRequestBuffer (response) read indices\nbool dap_edpt_xfer_cb(uint8_t __unused rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)\n{\n\tconst uint8_t ep_dir = tu_edpt_dir(ep_addr);\n\n\tif(ep_dir == TUSB_DIR_IN)\n\t{\n\t\tif(xferred_bytes >= 0u && xferred_bytes <= DAP_PACKET_SIZE)\n\t\t{\n\t\t\txSemaphoreTake(edpt_spoon, portMAX_DELAY);\n\t\t\tUSBResponseBuffer.rptr++;\n\t\t\t// This checks that the buffer was not empty in DAP thread, which means the next buffer was not queued up for the in endpoint callback\n\t\t\t// So, queue up the buffer at the new read index, since we expect read to catch up to write at this point.\n\t\t\t// It is possible for the read index to be multiple spaces behind the write index (if the USB callbacks are lagging behind dap thread),\n\t\t\t// so we account for this by only setting wasEmpty to true if the next callback will empty the buffer\n\t\t\tif(!USBResponseBuffer.wasEmpty)\n\t\t\t{\n\t\t\t\tusbd_edpt_xfer(rhport, ep_addr, RD_SLOT_PTR(USBResponseBuffer), USBResponseBuffer.data_len[RD_IDX(USBResponseBuffer)]);\n\t\t\t\tUSBResponseBuffer.wasEmpty = (USBResponseBuffer.rptr + 1) == USBResponseBuffer.wptr;\n\t\t\t}\n\t\t\txSemaphoreGive(edpt_spoon);\n\t\t\t//  Wake up DAP thread after processing the callback\n\t\t\txTaskNotify(dap_taskhandle, 0, eSetValueWithOverwrite);\n\t\t\treturn true;\n\t\t}\n\t\treturn false;\n\n\t} else if(ep_dir == TUSB_DIR_OUT) {\n\n\t\tif(xferred_bytes >= 0u && xferred_bytes <= DAP_PACKET_SIZE)\n\t\t{\n\t\t\txSemaphoreTake(edpt_spoon, portMAX_DELAY);\n\t\t\t// Only queue the next buffer in the out callback if the buffer is not full\n\t\t\t// If full, we set the wasFull flag, which will be checked by dap thread\n\t\t\tif(!buffer_full(&USBRequestBuffer))\n\t\t\t{\n\t\t\t\tUSBRequestBuffer.wptr++;\n\t\t\t\tusbd_edpt_xfer(rhport, ep_addr, WR_SLOT_PTR(USBRequestBuffer), DAP_PACKET_SIZE);\n\t\t\t\tUSBRequestBuffer.wasFull = false;\n\t\t\t}\n\t\t\telse {\n\t\t\t\tUSBRequestBuffer.wasFull = true;\n\t\t\t}\n\t\t\txSemaphoreGive(edpt_spoon);\n\t\t\t//  Wake up DAP thread after processing the callback\n\t\t\txTaskNotify(dap_taskhandle, 0, eSetValueWithOverwrite);\n\t\t\treturn true;\n\t\t}\n\t\treturn false;\n\t}\n\treturn false;\n}\n\nvoid dap_thread(void *ptr)\n{\n\tuint32_t n;\n\tuint32_t cmd;\n\tuint16_t resp_len;\n\tdo\n\t{\n\t\t// Wait for usb CB wake\n\t\txTaskNotifyWait(0, 0xFFFFFFFFu, &cmd, 1);\n\n\t\twhile(USBRequestBuffer.rptr != USBRequestBuffer.wptr)\n\t\t{\n\t\t\t/*\n\t\t\t * Atomic command support - buffer QueueCommands, but don't process them\n\t\t\t * until a non-QueueCommands packet is seen.\n\t\t\t */\n\t\t\tn = USBRequestBuffer.rptr;\n\t\t\twhile (USBRequestBuffer.data[n % DAP_PACKET_COUNT][0] == ID_DAP_QueueCommands) {\n\t\t\t\tprobe_info(\"%lu %lu DAP queued cmd %s len %02x\\n\",\n\t\t\t\t\t       USBRequestBuffer.wptr, USBRequestBuffer.rptr,\n\t\t\t\t\t       dap_cmd_string[USBRequestBuffer.data[n % DAP_PACKET_COUNT][0]], USBRequestBuffer.data[n % DAP_PACKET_COUNT][1]);\n\t\t\t\tUSBRequestBuffer.data[n % DAP_PACKET_COUNT][0] = ID_DAP_ExecuteCommands;\n\t\t\t\tn++;\n\t\t\t\twhile (n == USBRequestBuffer.wptr) {\n\t\t\t\t\t/* Need yield in a loop here, as IN callbacks will also wake the thread */\n\t\t\t\t\tprobe_info(\"DAP wait\\n\");\n\t\t\t\t\tvTaskSuspend(dap_taskhandle);\n\t\t\t\t}\n\t\t\t}\n\t\t\t// Read a single packet from the USB buffer into the DAP Request buffer\n\t\t\tprobe_info(\"%lu %lu DAP cmd %s len %02x\\n\",\n\t\t\t\t\t   USBRequestBuffer.wptr, USBRequestBuffer.rptr,\n\t\t\t\t\t   dap_cmd_string[*RD_SLOT_PTR(USBRequestBuffer)], *(RD_SLOT_PTR(USBRequestBuffer)+1));\n\n\t\t\t// If the buffer was full in the out callback, we need to queue up another buffer for the endpoint to consume, now that we know there is space in the buffer.\n\t\t\txSemaphoreTake(edpt_spoon, portMAX_DELAY); // Suspend the scheduler to safely update the write index\n\t\t\tif(USBRequestBuffer.wasFull)\n\t\t\t{\n\t\t\t\tUSBRequestBuffer.wptr++;\n\t\t\t\tusbd_edpt_xfer(_rhport, _out_ep_addr, WR_SLOT_PTR(USBRequestBuffer), DAP_PACKET_SIZE);\n\t\t\t\tUSBRequestBuffer.wasFull = false;\n\t\t\t}\n\t\t\txSemaphoreGive(edpt_spoon);\n\n\t\t\tresp_len = DAP_ExecuteCommand(RD_SLOT_PTR(USBRequestBuffer), WR_SLOT_PTR(USBResponseBuffer)) & 0xffff;\n\t\t\tUSBRequestBuffer.rptr++;\n\t\t\tprobe_info(\"%lu %lu DAP resp %s len %u\\n\",\n\t\t\t\t\t   USBResponseBuffer.wptr, USBResponseBuffer.rptr,\n\t\t\t\t\t   dap_cmd_string[*WR_SLOT_PTR(USBResponseBuffer)], resp_len);\n\n\t\t\tUSBResponseBuffer.data_len[WR_IDX(USBResponseBuffer)] = resp_len;\n\t\t\t//  Suspend the scheduler to avoid stale values/race conditions between threads\n\t\t\txSemaphoreTake(edpt_spoon, portMAX_DELAY);\n\n\t\t\tif(buffer_empty(&USBResponseBuffer))\n\t\t\t{\n\t\t\t\tUSBResponseBuffer.wptr++;\n\n\t\t\t\tusbd_edpt_xfer(_rhport, _in_ep_addr, RD_SLOT_PTR(USBResponseBuffer), USBResponseBuffer.data_len[RD_IDX(USBResponseBuffer)]);\n\t\t\t} else {\n\n\t\t\t\tUSBResponseBuffer.wptr++;\n\n\t\t\t\t// The In callback needs to check this flag to know when to queue up the next buffer.\n\t\t\t\tUSBResponseBuffer.wasEmpty = false;\n\t\t\t}\n\t\t\txSemaphoreGive(edpt_spoon);\n\t\t}\n\t} while (1);\n}\n\n",
              (ROOT / "overlay/dap_endpoint.c").read_text(encoding="utf-8"))
        patch(stage / "src/tusb_edpt_handler.h",
              "void dap_thread(void *ptr);",
              "void dap_thread(void *ptr);\nvoid picospectre_dap_usb_service(void);")
        patch(stage / "include/DAP_config.h",
              "#define DAP_PACKET_COUNT        8U",
              "#define DAP_PACKET_COUNT        1U")
        # Persistent owner cancellation and truthful protocol capabilities.
        patch(stage / "src/tusb_edpt_handler.h",
              "void picospectre_dap_usb_service(void);",
              "void picospectre_dap_usb_service(void);\nvoid picospectre_dap_session_stop(void);\nbool picospectre_dap_cancelled(void);")
        patch(stage / "src/probe.c",
              "#include \"pio_wait_policy.h\"",
              "#include \"pio_wait_policy.h\"\n#include \"tusb_edpt_handler.h\"")
        patch(stage / "src/probe.c",
              "        if (!probe_healthy()) return false;\n        if (picospectre_wait_expired",
              "        if (!probe_healthy()) return false;\n        if (picospectre_dap_cancelled()) { probe_cancel(); return false; }\n        if (picospectre_wait_expired")
        patch(stage / "src/probe.c",
              "    if (!probe_healthy()) return false;\n    if (!picospectre_bit_count_valid",
              "    if (!probe_healthy()) return false;\n    if (picospectre_dap_cancelled()) { probe_cancel(); return false; }\n    if (!picospectre_bit_count_valid")
        patch(stage / "src/probe.c",
              "        fault_latched = false;\n        ready = false;",
              "        fault_latched = false;\n        ready = false;\n        if (picospectre_dap_cancelled()) { probe_cancel(); return; }")
        patch(stage / "src/probe.c",
              "    if (probe.initted && div != swclk_divider) {",
              "    if (picospectre_dap_cancelled()) { probe_cancel(); return false; }\n    if (probe.initted && div != swclk_divider) {")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "/* Atomic Commands  */     (1U << 4)       |",
              "/* Atomic commands disabled */ 0U |")
        patch(stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c",
              "info[0] = DAP_PACKET_COUNT - 2; // HACK to avoid ring buffer fullness",
              "info[0] = DAP_PACKET_COUNT;")
        patch(stage / "include/DAP_config.h",
              "#define TIMESTAMP_CLOCK         1000000U      ///< Timestamp clock in Hz (0 = timestamps not supported).",
              "#define TIMESTAMP_CLOCK 0U /* timestamp requests not supported in M1 */")
        shutil.copyfile(ROOT / "overlay/session_policy.h",
                        stage / "include/session_policy.h")
        # F-01: no SDK stdio backend may claim the target UART or USB.
        patch(stage / "CMakeLists.txt",
              "pico_set_binary_type(debugprobe copy_to_ram)",
              "pico_enable_stdio_uart(debugprobe 0)\npico_enable_stdio_usb(debugprobe 0)\n\npico_set_binary_type(debugprobe copy_to_ram)")
        # I-09: specialize the pinned TinyUSB CDC template at compile time.
        desc = stage / "src/usb_descriptors.c"
        tinyusb_usbd = sdk / LOCK["tinyusb"]["path"] / "src/device/usbd.h"
        cdc_template = cdc_descriptor_template(tinyusb_usbd.read_text(encoding="utf-8"))
        patch(desc, "uint8_t desc_configuration[] =", cdc_template +
              "\n\nuint8_t const desc_configuration[] =")
        patch(desc, "TUD_CDC_DESCRIPTOR(ITF_NUM_CDC_COM,",
              "PICOSPECTRE_CDC_DESCRIPTOR(ITF_NUM_CDC_COM,")
        patch(desc,
              "  /* Hack in CAP_BREAK support */\n  desc_configuration[CONFIG_TOTAL_LEN - TUD_RPI_RESET_DESC_LEN - TUD_CDC_DESC_LEN + 8 + 9 + 5 + 5 + 4 - 1] = 0x6;\n", "")
        # F-05: RP2040 watchdog and shared heartbeat policy.
        shutil.copyfile(ROOT / "overlay/fault_policy.h", stage / "include/fault_policy.h")
        shutil.copyfile(ROOT / "overlay/fault_entry.S", stage / "src/fault_entry.S")
        patch(stage / "CMakeLists.txt", "        src/main.c\n",
              "        src/main.c\n        src/fault_entry.S\n")
        # S-01/S-02: set the policy on the target that compiles the SDK sources.
        patch(stage / "CMakeLists.txt", "    PICO_ENABLE_USB_RESET_VIA_VENDOR_INTERFACE=1\n",
              "    PICO_ENABLE_USB_RESET_VIA_VENDOR_INTERFACE=1\n" +
              "".join(f"    {macro}={value}\n" for macro, value in USB_RESET_MODES.items()) +
              "    PICO_PANIC_FUNCTION=picospectre_panic\n"
              "    PICO_PANIC_FUNCTION_DOES_NOT_RETURN=1\n")
        patch(stage / "src/tusb_edpt_handler.h",
              "bool picospectre_dap_cancelled(void);",
              "bool picospectre_dap_cancelled(void);\nbool picospectre_dap_watchdog_healthy(void);")
        patch(stage / "CMakeLists.txt", "        hardware_clocks\n",
              "        hardware_clocks\n        hardware_watchdog\n")
        # F-08: patch only SWD transfer cursor accounting (JTAG disabled).
        dap_source = stage / "CMSIS_DAP/CMSIS/DAP/Firmware/Source/DAP.c"
        dap_text = dap_source.read_text(encoding="utf-8")
        begin = dap_text.index("static uint32_t DAP_SWD_Transfer(")
        end = dap_text.index("// Process JTAG Transfer command", begin)
        swd = replace_once(dap_text[begin:end],
                           "  for (; request_count != 0U; request_count--) {\n    // Process canceled requests\n    request_value = *request++;\n    if ((request_value & DAP_TRANSFER_RnW) != 0U) {\n      // Read register\n      if ((request_value & DAP_TRANSFER_MATCH_VALUE) != 0U) {\n        // Read with value match\n        request += 4;\n      }\n    } else {\n      // Write register\n      request += 4;\n    }\n  }\n", "  /* Recompute consumed length from the validated original request, not\n   * the partially advanced cursor after an early SWD error. Compound\n   * commands are disabled; all dispatched transfer records are validated. */\n  request = request_head + 2;\n  request_count = request_head[1];\n  for (; request_count != 0U; request_count--) {\n    request_value = *request++;\n    if ((request_value & DAP_TRANSFER_RnW) == 0U ||\n        (request_value & DAP_TRANSFER_MATCH_VALUE) != 0U) {\n      request += 4;\n    }\n  }\n")
        dap_source.write_text(dap_text[:begin] + swd + dap_text[end:], encoding="utf-8")
        # Read actual SWD pad levels, never pretend an absent nRESET is asserted.
        patch(stage / "include/DAP_config.h",
              "PIN_SWCLK_TCK_IN  (void) {\n  return (0U);",
              "PIN_SWCLK_TCK_IN  (void) {\n  return gpio_get(PROBE_PIN_SWCLK);")
        patch(stage / "include/DAP_config.h",
              "PIN_SWDIO_TMS_IN  (void) {\n  return (0U);",
              "PIN_SWDIO_TMS_IN  (void) {\n  return gpio_get(PROBE_PIN_SWDIO);")
        patch(stage / "include/DAP_config.h",
              "  return probe_reset_level();\n#else\n  return (0U);",
              "  return probe_reset_level();\n#else\n  return (1U); /* absent reset: logical deasserted, not measured */")
        # Generated-tree invariants checked before publishing staging output.
        check_review_invariants(stage)
        (stage / "PICOSPECTRE-OFFLINE-ONLY.txt").write_text(
            "Compile/link inspection only. Invalid USB IDs; no USB startup. "
            "Do not flash or distribute as firmware.\n", encoding="utf-8")
        if output.exists() or output.is_symlink():
            raise ValueError("output appeared during preparation")
        stage.rename(output)
    print(f"Prepared offline-only source at {output}")
    print(f"SDK: {sdk}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--debugprobe", type=Path, required=True)
    parser.add_argument("--sdk", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    prepare(args.debugprobe, args.sdk, args.output)


if __name__ == "__main__":
    main()
