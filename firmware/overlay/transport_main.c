/* Picospectre persistent transport owners. Compile-only candidate. */
#include "FreeRTOS.h"
#include "task.h"
#include <pico/stdlib.h>
#include "tusb.h"
#include "probe_config.h"
#include "probe.h"
#include "cdc_uart.h"
#include "get_serial.h"
#include "tusb_edpt_handler.h"
#include "DAP.h"
#if PICO_SDK_VERSION_MAJOR >= 2
#include "bsp/board_api.h"
#else
#include "bsp/board.h"
#endif
#include <string.h>
#include "hardware/watchdog.h"
#include "hardware/structs/pads_bank0.h"
#include "hardware/regs/pads_bank0.h"
#include "hardware/sync.h"
#include "fault_policy.h"
#include "lcd_fault_rp2040.h"
#include "lcd_service.h"
#include "uart_capture.h"

TaskHandle_t dap_taskhandle, tud_taskhandle;
static volatile const bool offline_only = true;
static bool mounted_seen;

/* Fault path: no RTOS locks, allocator, UART logging or PIO ownership
 * transfer. Pad output-disable is independent of peripheral mux. A peer
 * may still be in a GPIO operation, so force a full watchdog reset rather
 * than claiming the pad writes alone provide permanent containment. */
/* Also entered by fault_entry.S after switching to the emergency stack. */
__attribute__((noreturn)) void fatal_reset(void) {
    (void)save_and_disable_interrupts();
    for (unsigned pin = 2; pin <= 5; ++pin) {
        hw_set_bits(&pads_bank0_hw->io[pin], PADS_BANK0_GPIO0_OD_BITS);
        hw_clear_bits(&pads_bank0_hw->io[pin],
                      PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS);
    }
    ps_lcd_emergency_park();
    /* SDK selects both processors and peripherals for watchdog reset.
     * Retain the watchdog_enable marker so next boot parks. */
    watchdog_enable(1, false);
    hw_set_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_TRIGGER_BITS);
    for (;;) tight_loop_contents();
}

static void park(void) {
    const uint pins[] = {2,3,4,5};
    for (unsigned i=0; i<4; ++i) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_disable_pulls(pins[i]);
    }
    for (;;) tight_loop_contents();
}
static void usb_thread(void *arg) {
    (void)arg;
    /* USB stack initialization and every task-context USB API share owner. */
    if (!tusb_init()) fatal_reset();
    for (;;) {
        tud_task_ext(0, false);
        if (mounted_seen && !tud_mounted()) {
            mounted_seen = false;
            picospectre_dap_session_stop();
            picospectre_cdc_session_reset();
        }
        if (tud_mounted() && !tud_suspended())
            picospectre_dap_usb_service();
        const bool uart_worked = cdc_task();
        if (picospectre_dap_watchdog_healthy()) watchdog_update();
        ps_lcd_uart_status(uart_worked);
        vTaskDelay(1);
    }
}
int main(void) {
    if (offline_only || watchdog_enable_caused_reboot()) {
        ps_lcd_emergency_park();
        park();
    }
    bi_decl_config();
    board_init();
    ps_lcd_spi1_rp2040_prepare();
    usb_serial_init();
    cdc_uart_init();
    dap_edpt_init();
    watchdog_enable(PS_WATCHDOG_TIMEOUT_MS, false);
    /* No task can run before the scheduler starts and affinities are set.
     * Allocation failure cannot attach USB. */
    if (xTaskCreate(dap_thread, "DAP", 1024, NULL,
                    tskIDLE_PRIORITY+1, &dap_taskhandle) != pdPASS) fatal_reset();
    if (xTaskCreate(usb_thread, "USB", 1024, NULL,
                    tskIDLE_PRIORITY+2, &tud_taskhandle) != pdPASS) fatal_reset();
#if configNUMBER_OF_CORES > 1
    vTaskCoreAffinitySet(dap_taskhandle, 1u << 1);
    vTaskCoreAffinitySet(tud_taskhandle, 1u << 0);
#endif
    TaskHandle_t lcd_task;
    if (xTaskCreate(ps_lcd_thread, "LCD", PS_LCD_STACK_WORDS, NULL,
                    tskIDLE_PRIORITY+1, &lcd_task) != pdPASS) fatal_reset();
    vTaskCoreAffinitySet(lcd_task, 1u << 0);
    TaskHandle_t storage_task;
    if (xTaskCreate(ps_capture_storage_thread, "CAPTURE", 512, NULL,
                    tskIDLE_PRIORITY, &storage_task) != pdPASS) fatal_reset();
    vTaskCoreAffinitySet(storage_task, 1u << 1);
    vTaskStartScheduler();
    fatal_reset();
    return 0;
}
void tud_mount_cb(void) {
    mounted_seen = true;
    picospectre_cdc_session_reset();
}
void tud_umount_cb(void) {
    mounted_seen = false;
    picospectre_dap_session_stop();
    picospectre_cdc_session_reset();
}
void tud_suspend_cb(bool remote_wakeup_en) {
    (void)remote_wakeup_en;
    /* Do not recycle in-flight USB buffers on suspend. Require a USB bus reset
     * before accepting DAP work again. */
    picospectre_dap_session_stop();
    picospectre_cdc_session_reset();
}
void tud_resume_cb(void) {
    /* No automatic target re-drive. DAP requires a USB bus reset. */
}
uint16_t tud_hid_get_report_cb(uint8_t itf, uint8_t id, hid_report_type_t type,
                               uint8_t *buf, uint16_t n) {
    (void)itf; (void)id; (void)type; (void)buf; (void)n; return 0;
}
void tud_hid_set_report_cb(uint8_t itf, uint8_t id, hid_report_type_t type,
                           uint8_t const *buf, uint16_t n) {
    (void)itf; (void)id; (void)type; (void)buf; (void)n;
}
extern uint8_t const desc_ms_os_20[];
bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                tusb_control_request_t const *request) {
    if (stage != CONTROL_STAGE_SETUP) return true;
    if (request->bmRequestType_bit.type != TUSB_REQ_TYPE_VENDOR ||
        request->bRequest != 1 || request->wIndex != 7) return false;
    uint16_t total_len;
    memcpy(&total_len, desc_ms_os_20+8, 2);
    return tud_control_xfer(rhport, request, (void*)desc_ms_os_20, total_len);
}
void vApplicationTickHook(void) {}
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)task; (void)name;
    fatal_reset();
}
void vApplicationMallocFailedHook(void) { fatal_reset(); }
