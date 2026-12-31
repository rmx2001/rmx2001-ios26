/*
 * Realme 6 (RMX2001, MT6785T) Novatek NT36672C_NF touch screen driver using HW SPI3 (0x11013000).
 * Activated with boot-arg touchscreen=4. Never resets the chip (GPIO2 stays HIGH).
 *
 * Root cause found in v20 live COM12 capture:
 *   Sending nvt_set_page(0x22D00) immediately before every read returns a stale FWINFO echo
 *   (0a f5 10 24 04 38 ...). Reading EVENT_BUF without per-poll set_page (nvt_read_nopage,
 *   matching Android nvt_get_touch_points() and hakios-xaga) returns live touch reports.
 *
 * Coordinates mapped for fbfit=1/2/3 on 1080x2400.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/redwood_input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void redwood_keep(const char *format, ...) __printflike(1, 2);

#define SPI3_PHYS       0x11013000
#define GPIO_PHYS       0x10005000
#define TOP_PHYS        0x10000000
#define INFRA_PHYS      0x10001000
#define IOCFG_RT_PHYS   0x11EA0000
#define IOCFG_LT_PHYS   0x11F20000

static vm_offset_t spi, gpio, top, infra, iocfg_rt, iocfg_lt;

static inline uint32_t rd(vm_offset_t base, uint32_t at)
{
	return *(volatile uint32_t *)(base + at);
}

static inline void wr(vm_offset_t base, uint32_t at, uint32_t value)
{
	*(volatile uint32_t *)(base + at) = value;
	__asm__ volatile ("dsb sy" ::: "memory");
}

#define CMD             0x18u
#define STATUS          0x1cu
#define STATUS1         0x20u
#define CMD_BASE        ((1u << 12) | (1u << 13))

#define PIN_IRQ         1u
#define PIN_MO          150u
#define PIN_CS          153u
#define PIN_CLK         165u
#define PIN_MI          166u

static inline void pin_mode(unsigned pin, uint32_t func)
{
	uint32_t off = 0x300u + (pin / 8u) * 0x10u;
	uint32_t sh = (pin % 8u) * 4u;
	wr(gpio, off, (rd(gpio, off) & ~(0xfu << sh)) | ((func & 0xfu) << sh));
}

static inline bool irq_level(void)
{
	return ((rd(gpio, 0x200u) >> PIN_IRQ) & 1u) != 0;
}

static void hw_spi3_setup(void)
{
	wr(iocfg_rt, 0x60u, rd(iocfg_rt, 0x60u) | (1u << 5));
	wr(iocfg_lt, 0x40u, rd(iocfg_lt, 0x40u) | (1u << 4));
	wr(iocfg_lt, 0x60u, rd(iocfg_lt, 0x60u) & ~(1u << 4));
	wr(iocfg_lt, 0x80u, rd(iocfg_lt, 0x80u) | (1u << 4));
	pin_mode(PIN_IRQ, 0);
	wr(gpio, 0x008u, 1u << PIN_IRQ);

	pin_mode(PIN_MO, 1);
	pin_mode(PIN_CS, 1);
	pin_mode(PIN_CLK, 1);
	pin_mode(PIN_MI, 1);

	wr(top, 0x78u, (3u << 8) | (1u << 15));
	wr(top, 0x04u, 1u << 21);          /* 26MHz spi_sel */
	wr(infra, 0xa8u, 1u << 10);        /* ungate SPI3 */
	wr(spi, CMD, 4u);
	wr(spi, CMD, 0u);
	wr(spi, 0x28u, 12u | (12u << 16)); /* 26MHz / 26 = 1MHz */
	wr(spi, 0x00u, 5u | (5u << 16));
	wr(spi, 0x24u, 0u);                /* PAD_SEL = 0 (SPI3_A) */
}

static int transfer_atomic(const uint8_t *tx, uint8_t *rx, unsigned len)
{
	unsigned done = 0;
	int paused = 0;
	if (!len || len > 256u) return -1;
	wr(spi, CMD, CMD_BASE | 4u);
	delay(1);
	wr(spi, CMD, CMD_BASE);
	(void)rd(spi, STATUS);
	while (done < len) {
		unsigned count = (len - done) > 32u ? 32u : (len - done);
		uint32_t cmd = CMD_BASE;
		wr(spi, 0x04u, ((count - 1u) << 16) | 5u);
		for (unsigned i = 0; i < count; i += 4) {
			uint32_t word = 0;
			for (unsigned j = 0; j < 4 && i + j < count; j++)
				word |= (uint32_t)(tx ? tx[done + i + j] : 0u) << (8u * j);
			wr(spi, 0x10u, word);
		}
		if (done + count < len) cmd |= (1u << 4);
		wr(spi, CMD, cmd | (paused ? 2u : 1u));
		delay(count * 8u + 14u);
		unsigned timeout;
		for (timeout = 0; timeout < 2000; timeout++) {
			if (rd(spi, STATUS1) & 1u) break;
			delay(10);
		}
		if (timeout == 2000) {
			wr(spi, CMD, CMD_BASE | 4u);
			wr(spi, CMD, CMD_BASE);
			return -1;
		}
		(void)rd(spi, STATUS);
		paused = (done + count < len);
		for (unsigned i = 0; i < count; i += 4) {
			uint32_t word = rd(spi, 0x14u);
			for (unsigned j = 0; j < 4 && i + j < count; j++)
				if (rx) rx[done + i + j] = (uint8_t)(word >> (8u * j));
		}
		done += count;
	}
	delay(5);
	return paused ? -1 : 0;
}

static int transfer(const uint8_t *tx, uint8_t *rx, unsigned len)
{
	boolean_t intr = ml_set_interrupts_enabled(FALSE);
	int err = transfer_atomic(tx, rx, len);
	ml_set_interrupts_enabled(intr);
	return err;
}

#define EVENT_BUF       0x22D00u
#define EVENT_FWINFO    0x78u
#define EVENT_RESET     0x60u
#define REPORT_LEN      65u
#define MAX_FINGERS     10u

static int nvt_set_page(uint32_t addr)
{
	uint8_t buf[3] = { 0xffu, (uint8_t)((addr >> 15) & 0xffu), (uint8_t)((addr >> 7) & 0xffu) };
	return transfer(buf, NULL, 3);
}

static int nvt_read_nopage(uint8_t off, uint8_t *data, uint32_t length)
{
	uint8_t tx[128] = { 0 }, rx[128] = { 0 };
	if (length > 126u) return -1;
	tx[0] = (uint8_t)(off & 0x7fu);
	if (transfer(tx, rx, length + 2u)) return -1;
	for (uint32_t i = 0; i < length; i++) data[i] = rx[2 + i];
	return 0;
}

static int nvt_read(uint32_t addr, uint8_t *data, uint32_t length)
{
	if (nvt_set_page(addr)) return -1;
	return nvt_read_nopage((uint8_t)(addr & 0x7fu), data, length);
}

#define PANEL_W         1080u
#define PANEL_H         2400u
#define FB_W            750u
#define FB_H            1624u

static uint32_t fit;

#define FIT1_H          ((PANEL_W * FB_H) / FB_W)
#define FIT1_Y0         (PANEL_H - FIT1_H)
#define FIT2_W          ((PANEL_H * FB_W) / FB_H)
#define FIT2_CROPX      ((FIT2_W - PANEL_W) / 2u)
#define FIT3_X0         ((PANEL_W - FB_W) / 2u)
#define FIT3_Y0         ((PANEL_H - FB_H) / 2u)

static uint32_t picture_x(uint32_t x)
{
	if (fit == 3) {
		int32_t v = (int32_t)x - (int32_t)FIT3_X0;
		if (v < 0) v = 0;
		if ((uint32_t)v >= FB_W) v = FB_W - 1u;
		return (uint32_t)v * 65535u / (FB_W - 1u);
	}
	if (fit == 2) return (x + FIT2_CROPX) * 65535u / (FIT2_W - 1u);
	return x * 65535u / (PANEL_W - 1u);
}

static uint32_t picture_y(uint32_t y)
{
	if (fit == 3) {
		int32_t v = (int32_t)y - (int32_t)FIT3_Y0;
		if (v < 0) v = 0;
		if ((uint32_t)v >= FB_H) v = FB_H - 1u;
		return (uint32_t)v * 65535u / (FB_H - 1u);
	}
	if (fit == 1) {
		int32_t v = (int32_t)y - (int32_t)FIT1_Y0;
		if (v < 0) v = 0;
		if ((uint32_t)v >= FIT1_H) v = FIT1_H - 1u;
		return (uint32_t)v * 65535u / (FIT1_H - 1u);
	}
	return y * 65535u / (PANEL_H - 1u);
}

static bool down[MAX_FINGERS];
static unsigned reports, touches, bad_packets, esd_reports, nvt_dn, nvt_up, nvt_mv;
static unsigned nvt_irq_lo, cs_ok, cs_bad, ff_cnt, echo_cnt, resync_cnt, resync_ok;
static unsigned ev_log_cnt, pkt_log_cnt;
static uint32_t last_x[MAX_FINGERS], last_y[MAX_FINGERS];

static bool is_fwinfo_echo(const uint8_t *b)
{
	return b[0] == 0x0au && b[1] == 0xf5u && b[2] == 0x10u &&
	    b[3] == 0x24u && b[4] == 0x04u && b[5] == 0x38u;
}

static bool is_all_ff(const uint8_t *b)
{
	for (unsigned i = 0; i < 6; i++) {
		if (b[i] != 0xffu) return false;
	}
	return true;
}

static bool nvt_checksum_ok(const uint8_t *b)
{
	uint8_t sum = 0;
	for (unsigned i = 0; i < 64; i++) sum = (uint8_t)(sum + b[i]);
	return ((uint8_t)((~sum) + 1u) == b[64]);
}

static void release_all(void)
{
	for (unsigned w = 0; w < MAX_FINGERS; w++) {
		if (down[w]) {
			nvt_up++;
			if (++ev_log_cnt <= 24) {
				printf("nvt-ev: UP(idle) f=%u x=%u y=%u\n", w, last_x[w], last_y[w]);
			}
			redwood_touch_post(REDWOOD_TOUCH_UP, w,
			    picture_x(last_x[w]), picture_y(last_y[w]));
			down[w] = false;
		}
	}
}

static void report(const uint8_t *buffer)
{
	bool seen[MAX_FINGERS] = { false };
	uint32_t nx[MAX_FINGERS] = { 0 }, ny[MAX_FINGERS] = { 0 };
	bool recover = true, wdt = true;

	for (unsigned i = 0; i < 6; i++) {
		if (buffer[i] != 0x77u) recover = false;
		if (buffer[i] != 0xfdu && buffer[i] != 0xfeu) wdt = false;
	}
	if (recover || wdt) {
		esd_reports++;
		return;
	}
	for (unsigned i = 0; i < MAX_FINGERS; i++) {
		uint32_t at = 6u * i;
		uint32_t which = buffer[at] >> 3;
		uint32_t kind = buffer[at] & 0x07u;
		uint32_t x, y;
		if (kind != 1 && kind != 2) continue;
		if (which == 0 || which > MAX_FINGERS) { bad_packets++; return; }
		which--;
		if (seen[which]) { bad_packets++; return; }
		x = ((uint32_t)buffer[at + 1] << 4) | (buffer[at + 3] >> 4);
		y = ((uint32_t)buffer[at + 2] << 4) | (buffer[at + 3] & 0x0fu);
		if (x > PANEL_W || y > PANEL_H) { bad_packets++; return; }
		if (x >= PANEL_W) x = PANEL_W - 1u;
		if (y >= PANEL_H) y = PANEL_H - 1u;
		seen[which] = true;
		nx[which] = x;
		ny[which] = y;
	}
	for (unsigned which = 0; which < MAX_FINGERS; which++) {
		if (seen[which]) {
			if (!down[which] || nx[which] != last_x[which] || ny[which] != last_y[which]) {
				touches++;
				if (!down[which]) {
					nvt_dn++;
					if (++ev_log_cnt <= 24) {
						printf("nvt-ev: DOWN f=%u x=%u y=%u\n", which, nx[which], ny[which]);
					}
				} else {
					nvt_mv++;
				}
				redwood_touch_post(down[which] ? REDWOOD_TOUCH_MOVE : REDWOOD_TOUCH_DOWN, which,
				    picture_x(nx[which]), picture_y(ny[which]));
			}
			last_x[which] = nx[which];
			last_y[which] = ny[which];
			down[which] = true;
		} else if (down[which]) {
			nvt_up++;
			if (++ev_log_cnt <= 24) {
				printf("nvt-ev: UP f=%u x=%u y=%u\n", which, last_x[which], last_y[which]);
			}
			redwood_touch_post(REDWOOD_TOUCH_UP, which,
			    picture_x(last_x[which]), picture_y(last_y[which]));
			down[which] = false;
		}
	}
	reports++;
}

static void latch_event_buf_and_flush(uint8_t *flush8)
{
	uint8_t tmp[8] = { 0 };
	(void)nvt_set_page(EVENT_BUF);
	(void)nvt_read_nopage(0x00u, flush8 ? flush8 : tmp, 8);
}

static void nvt_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint8_t buffer[REPORT_LEN] = { 0 }, info[16] = { 0 }, rst = 0;
	uint8_t flush8[8] = { 0 }, idle8[8] = { 0 };
	uint32_t poll_us = 500;
	unsigned errors = 0, reinits = 0, high_ticks = 0, ff_streak = 0, tick_cnt = 0;
	int auto_resync = 0;

	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	PE_parse_boot_argn("fbfit", &fit, sizeof(fit));
	if (poll_us < 100 || poll_us > 10000) poll_us = 500;

	spi = ml_io_map(SPI3_PHYS, 0x1000);
	gpio = ml_io_map(GPIO_PHYS, 0x1000);
	top = ml_io_map(TOP_PHYS, 0x1000);
	infra = ml_io_map(INFRA_PHYS, 0x1000);
	iocfg_rt = ml_io_map(IOCFG_RT_PHYS, 0x1000);
	iocfg_lt = ml_io_map(IOCFG_LT_PHYS, 0x1000);
	if (!spi || !gpio || !top || !infra || !iocfg_rt || !iocfg_lt) {
		thread_terminate(current_thread());
		return;
	}
	hw_spi3_setup();
	delay_for_interval(10, NSEC_PER_MSEC);
	(void)nvt_read(EVENT_BUF | EVENT_RESET, &rst, 1);
	(void)nvt_read(EVENT_BUF | EVENT_FWINFO, info, sizeof(info));
	latch_event_buf_and_flush(flush8);
	(void)nvt_read_nopage(0x00u, idle8, 8);

	printf("nvt: v21 nopage rst=%#x fw=%#x/%#x panel=%ux%u fbfit=%u poll=%uus irq=%u flush=%02x%02x%02x%02x idle=%02x%02x%02x%02x\n",
	    rst, info[0], info[1], ((uint32_t)info[4] << 8) | info[5],
	    ((uint32_t)info[6] << 8) | info[7], fit, poll_us, irq_level() ? 1u : 0u,
	    flush8[0], flush8[1], flush8[2], flush8[3],
	    idle8[0], idle8[1], idle8[2], idle8[3]);
	redwood_keep("nvt: v21 nopage %ux%u irq=%u",
	    ((uint32_t)info[4] << 8) | info[5], ((uint32_t)info[6] << 8) | info[7],
	    irq_level() ? 1u : 0u);

	for (;;) {
		bool irq_low = !irq_level();
		if (irq_low) {
			high_ticks = 0;
			nvt_irq_lo++;
			if (auto_resync) {
				latch_event_buf_and_flush(NULL);
			}
			if (nvt_read_nopage(0x00u, buffer, REPORT_LEN)) {
				errors++;
			} else {
				errors = 0;
				if (is_all_ff(buffer)) {
					ff_cnt++;
					ff_streak++;
					if (!auto_resync && ff_streak >= 2) {
						resync_cnt++;
						latch_event_buf_and_flush(NULL);
						if (nvt_read_nopage(0x00u, buffer, REPORT_LEN) == 0 &&
						    !is_all_ff(buffer) && !is_fwinfo_echo(buffer)) {
							resync_ok++;
							if (resync_ok >= 2) {
								auto_resync = 1;
								printf("nvt: auto_resync ON (flush before each nopage read)\n");
							}
						}
					}
				} else {
					ff_streak = 0;
				}
				if (is_fwinfo_echo(buffer)) {
					echo_cnt++;
					/* Flush once immediately so next poll gets live report */
					(void)nvt_read_nopage(0x00u, buffer, REPORT_LEN);
				}
				if (!is_all_ff(buffer) && !is_fwinfo_echo(buffer)) {
					bool ok = nvt_checksum_ok(buffer);
					if (ok) cs_ok++; else cs_bad++;
					if (++pkt_log_cnt <= 5) {
						printf("nvt-r#%u ar=%d cs=%s b=%02x%02x%02x%02x%02x%02x %02x%02x%02x%02x%02x%02x b64=%02x\n",
						    pkt_log_cnt, auto_resync, ok ? "ok" : "bad",
						    buffer[0],buffer[1],buffer[2],buffer[3],buffer[4],buffer[5],
						    buffer[6],buffer[7],buffer[8],buffer[9],buffer[10],buffer[11],
						    buffer[64]);
					}
					if (ok) {
						report(buffer);
					}
				}
			}
			if (errors >= 10) {
				release_all();
				reinits++;
				if (reinits <= 10 || (reinits % 50) == 0) {
					printf("nvt: recover #%u (err=%u r=%u d=%u mv=%u u=%u)\n",
					    reinits, errors, reports, nvt_dn, nvt_mv, nvt_up);
				}
				hw_spi3_setup();
				delay_for_interval(5, NSEC_PER_MSEC);
				latch_event_buf_and_flush(NULL);
				errors = 0;
				ff_streak = 0;
			}
		} else {
			ff_streak = 0;
			if (++high_ticks >= 40u) {
				/* ~20ms continuously idle HIGH: ensure no stuck contact */
				release_all();
				high_ticks = 40u;
			}
		}
		if ((++tick_cnt % 10000u) == 0u) {
			redwood_keep("nvt: il=%u r=%u d=%u mv=%u u=%u cs=%u/%u ff=%u ec=%u rs=%u/%u ar=%d",
			    nvt_irq_lo, reports, nvt_dn, nvt_mv, nvt_up,
			    cs_ok, cs_bad, ff_cnt, echo_cnt, resync_cnt, resync_ok, auto_resync);
		}
		delay_for_interval(irq_low ? 1000u : poll_us, NSEC_PER_USEC);
	}
	thread_terminate(current_thread());
}

void redwood_nvt_init(void)
{
	uint32_t which = 0;
	thread_t thread;
	if (!PE_parse_boot_argn("touchscreen", &which, sizeof(which)) || which != 4) return;
	if (kernel_thread_start(nvt_thread, NULL, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
