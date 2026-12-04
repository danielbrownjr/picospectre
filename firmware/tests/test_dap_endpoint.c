/* Deterministic host integration of the actual endpoint implementation.
 * Mock USB and DAP hardware. Scheduling interleavings are injected at the
 * dispatch boundary; not a real multicore or TinyUSB/DCD timing test. */
#include <assert.h>
#include <string.h>
#include "../overlay/dap_endpoint.c"
static uint64_t now;
static unsigned held, submits, opens, executions, cancels, setups;
static uint8_t submitted_ep, *submitted_buf;
static uint16_t submitted_len;
static bool fail_submit, reset_during_execute, timeout_during_execute;
static bool in_worker, reset_during_retirement;
uint64_t time_us_64(void) { return now; }
void critical_section_init(critical_section_t *c) { c->held=0; }
void critical_section_enter_blocking(critical_section_t *c) {
    assert(!c->held && !held); c->held=1; held=1;
}
void critical_section_exit(critical_section_t *c) {
    assert(c->held && held); c->held=0; held=0;
}
uint16_t tu_edpt_packet_size(const tusb_desc_endpoint_t *e) { return e->wMaxPacketSize; }
bool usbd_edpt_open(uint8_t p,const tusb_desc_endpoint_t *e) {
    (void)p; (void)e; assert(!held && !in_worker); ++opens; return true;
}
bool usbd_edpt_xfer(uint8_t p,uint8_t e,uint8_t *buf,uint16_t n) {
    (void)p; assert(!held && !in_worker);
    ++submits; submitted_ep=e; submitted_buf=buf; submitted_len=n;
    return !fail_submit;
}
uint32_t probe_requested_swclk_hz(void) { return 1000000; }
void ps_lcd_dap_status(uint32_t hz) { (void)hz; assert(!held); }
void DAP_Setup(void) { assert(!held && in_worker); ++setups; }
void probe_cancel(void) {
    assert(!held && in_worker);
    ++cancels;
    if (reset_during_retirement) {
        reset_during_retirement = false;
        in_worker = false;
        dap_edpt_reset(0);
        in_worker = true;
    }
}
void vTaskDelay(unsigned n) { (void)n; assert(0); }
uint32_t DAP_ExecuteCommand(const uint8_t *r,uint8_t *s) {
    assert(!held && in_worker); ++executions;
    if (reset_during_execute) {
        reset_during_execute=false;
        /* Simulate USB reset while the other core executes a packet. */
        in_worker=false; dap_edpt_reset(0); in_worker=true;
        assert(picospectre_dap_cancelled());
    }
    if (timeout_during_execute) {
        timeout_during_execute=false; now+=PS_PACKET_TIMEOUT_US;
        assert(picospectre_dap_cancelled());
    }
    s[0]=r[0]; s[1]=0x42; return 2;
}
static bool step(void) {
    in_worker=true; bool work=dap_worker_step(); in_worker=false; return work;
}
static void service(void) { assert(!in_worker); picospectre_dap_usb_service(); }
static struct __attribute__((packed)) {
    tusb_desc_interface_t itf; tusb_desc_endpoint_t ep[2];
} descriptors = {
    .itf={.bLength=9,.bNumEndpoints=2,.bInterfaceClass=255},
    .ep={{.bLength=7,.bDescriptorType=5,.bEndpointAddress=4,.bmAttributes={.xfer=2},.wMaxPacketSize=64},
         {.bLength=7,.bDescriptorType=5,.bEndpointAddress=0x85,.bmAttributes={.xfer=2},.wMaxPacketSize=64}}
};
static void open_itf(void) {
    assert(dap_edpt_open(0,&descriptors.itf,sizeof descriptors)==sizeof descriptors);
}
static void start_session(void) {
    dap_edpt_reset(0); open_itf(); unsigned before=submits;
    service(); assert(submits==before); /* acknowledgement before OUT */
    assert(step()); service(); assert(submits==before+1 && submitted_ep==4);
}
static void receive(const uint8_t *bytes,uint16_t n) {
    assert(submitted_ep==4 && submitted_len==64);
    memcpy(submitted_buf,bytes,n);
    assert(dap_edpt_xfer_cb(0,4,XFER_RESULT_SUCCESS,n));
}
static void complete_in(void) {
    assert(submitted_ep==0x85);
    assert(dap_edpt_xfer_cb(0,0x85,XFER_RESULT_SUCCESS,submitted_len));
}
int main(void) {
    const uint8_t info[]={0,0xff}, abort[]={7}, reset[]={0x0a}, malformed[]={0x11};
    dap_edpt_init();
    assert(!picospectre_dap_watchdog_healthy());
    start_session(); assert(picospectre_dap_watchdog_healthy());
    receive(info,2); unsigned before=submits; service(); assert(submits==before);
    assert(step()); service(); assert(submitted_ep==0x85 && submitted_len==2);
    assert(submitted_buf[0]==0 && submitted_buf[1]==0x42);
    before=submits; service(); assert(submits==before); complete_in(); service();
    assert(submitted_ep==4);
    receive(abort,1); before=executions; assert(step()); assert(executions==before);
    service(); assert(submitted_ep==4); /* no unsolicited IN */
    receive(reset,1); assert(step()); service();
    assert(submitted_ep==0x85 && submitted_len==3 && submitted_buf[1]==DAP_ERROR && submitted_buf[2]==0);
    complete_in(); service(); receive(malformed,1); before=executions; assert(step());
    assert(executions==before); service(); assert(submitted_len==1 && submitted_buf[0]==ID_DAP_Invalid);
    complete_in(); service(); receive(info,2); reset_during_execute=true;
    before=submits; assert(step()); assert(!response_ready); open_itf(); service(); assert(submits==before);
    assert(step()); service(); assert(submitted_ep==4 && submits==before+1);
    receive(info,2); timeout_during_execute=true; assert(step()); service();
    assert(submitted_ep==0x85 && submitted_len==1 && submitted_buf[0]==ID_DAP_Invalid);
    complete_in(); service();
    /* N-01: TinyUSB deconfigure calls class reset then unmount.
     * Reconfigure alone stays fenced; bus reset recovers. */
    dap_edpt_reset(0); picospectre_dap_session_stop(); open_itf(); assert(step());
    before=submits; service(); assert(submits==before && endpoint_fault);
    start_session();
    /* Suspend with in-flight OUT: no buffer reuse on resume. */
    picospectre_dap_session_stop(); assert(step()); before=submits; service();
    assert(submits==before && rx_pending);
    assert(!dap_edpt_xfer_cb(0,4,XFER_RESULT_SUCCESS,2));
    start_session();
    /* Failed transfer and failed submission latch fault and retire worker. */
    assert(!dap_edpt_xfer_cb(0,4,XFER_RESULT_FAILED,0)); assert(step());
    before=submits; service(); assert(submits==before && endpoint_fault);
    dap_edpt_reset(0); open_itf(); assert(step()); fail_submit=true; service(); fail_submit=false;
    assert(endpoint_fault); assert(step()); before=submits; service(); assert(submits==before);
    start_session(); receive(info,2); assert(step()); service();
    assert(!dap_edpt_xfer_cb(0,0x85,XFER_RESULT_SUCCESS,1)); assert(step());
    assert(endpoint_fault); assert(cancels>0 && setups>0 && opens>0);

    /* A second USB reset during worker retirement invalidates its ack. */
    start_session();
    receive(info, 2);
    assert(step() && response_ready);
    dap_edpt_reset(0);
    open_itf();
    reset_during_retirement = true;
    before = submits;
    unsigned retired = cancels;
    assert(step() && !reset_during_retirement);
    open_itf();
    service();
    assert(submits == before && !response_ready && cancels == retired + 1);
    assert(step() && cancels == retired + 2);
    service();
    assert(submits == before + 1 && submitted_ep == 4 && !response_ready);
    return 0;
}
