/*
 * MT6359 vibrator / haptics driver for Realme 6 (RMX2001 / MT6785T).
 *
 * Verified against RMX2001 live DT (vibrator@0: vib_vol=0x0b, vib_timer=0x1e)
 * and realme-mt6785-devs/android_kernel_realme_mt6785:
 *   drivers/misc/mediatek/include/mt-plat/mt6785/include/mach/upmu_hw.h
 *   drivers/misc/mediatek/vibrator/mt6785/vibrator.c
 *
 * Registers (behind PWRAP WACS2, serialized via redwood_pwrap_lock):
 *   MT6359_LDO_VIBR_CON0 = 0x1d4a  (bit 0: RG_LDO_VIBR_EN)
 *   MT6359_VIBR_ANA_CON0 = 0x1fb0  (bits [11:8]: RG_VIBR_VOSEL)
 *     0x00=1.2V, 0x01=1.3V, 0x02=1.5V, 0x04=1.8V, 0x05=2.0V,
 *     0x08=2.7V, 0x09=2.8V, 0x0b=3.0V (RMX2001 DTS default), 0x0d=3.3V
 *
 * Sysctls:
 *   kern.redwood.vibr      (RW int): pulse duration in ms (1..2000; 0 stops)
 *   kern.redwood.vibr_vol  (RW int): RG_VIBR_VOSEL selector (0..13; default 11 = 3.0V)
 * Boot-arg:
 *   vibr_step=0 disables init, vibr_step=1 enables + 35 ms welcome pulse (default 1)
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/redwood_input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void redwood_keep(const char *format, ...) __printflike(1, 2);
extern void delay_for_interval(uint32_t interval, uint32_t scale_factor);
extern kern_return_t thread_terminate(thread_t thread);

#define PWRAP_BASE              0x1000d000ULL
#define PWRAP_WACS2_CMD         0xc20
#define PWRAP_WACS2_RDATA       0xc24
#define PWRAP_WACS2_VLDCLR      0xc28
#define PWRAP_FSM(r)            (((r) >> 16) & 7u)

#define MT6359_LDO_VIBR_CON0    0x1d4au
#define MT6359_VIBR_ANA_CON0    0x1fb0u
#define VIBR_EN_BIT             (1u << 0)
#define VIBR_VOSEL_SHIFT        8u
#define VIBR_VOSEL_MASK         (0xFu << VIBR_VOSEL_SHIFT)
#define VIBR_VOSEL_DEFAULT      0x0Bu /* 3.0 V from RMX2001 DTS */

static volatile uint32_t *vibr_pwrap;
static int vibr_vol_sel = VIBR_VOSEL_DEFAULT;
static volatile uint32_t vibr_seq;
static volatile bool vibr_ready;

static bool
vibr_wait(uint32_t state)
{
	for (uint32_t spin = 0; spin < 200000; spin++) {
		if (PWRAP_FSM(vibr_pwrap[PWRAP_WACS2_RDATA / 4]) == state) {
			return true;
		}
	}
	return false;
}

static bool
vibr_pmic_read(uint32_t reg, uint16_t *out)
{
	bool ok = false;

	if (vibr_pwrap == NULL) {
		return false;
	}
	redwood_pwrap_lock();
	if (vibr_wait(0)) {
		vibr_pwrap[PWRAP_WACS2_CMD / 4] = (reg >> 1) << 16;
		if (vibr_wait(6)) {
			*out = (uint16_t)vibr_pwrap[PWRAP_WACS2_RDATA / 4];
			vibr_pwrap[PWRAP_WACS2_VLDCLR / 4] = 1;
			ok = true;
		}
	}
	redwood_pwrap_unlock();
	return ok;
}

static bool
vibr_pmic_write(uint32_t reg, uint16_t val)
{
	bool ok = false;

	if (vibr_pwrap == NULL) {
		return false;
	}
	redwood_pwrap_lock();
	if (vibr_wait(0)) {
		vibr_pwrap[PWRAP_WACS2_CMD / 4] = (1u << 31) | ((reg >> 1) << 16) | val;
		ok = vibr_wait(0);
	}
	redwood_pwrap_unlock();
	return ok;
}

static bool
vibr_set_hw(bool on)
{
	uint16_t con0 = 0, ana0 = 0;

	if (on) {
		uint16_t sel = (uint16_t)(vibr_vol_sel & 0xF);
		if (vibr_pmic_read(MT6359_VIBR_ANA_CON0, &ana0)) {
			ana0 = (uint16_t)((ana0 & ~VIBR_VOSEL_MASK) | (sel << VIBR_VOSEL_SHIFT));
			(void)vibr_pmic_write(MT6359_VIBR_ANA_CON0, ana0);
		}
		if (!vibr_pmic_read(MT6359_LDO_VIBR_CON0, &con0)) {
			return false;
		}
		return vibr_pmic_write(MT6359_LDO_VIBR_CON0, (uint16_t)(con0 | VIBR_EN_BIT));
	}
	if (!vibr_pmic_read(MT6359_LDO_VIBR_CON0, &con0)) {
		return false;
	}
	return vibr_pmic_write(MT6359_LDO_VIBR_CON0, (uint16_t)(con0 & ~VIBR_EN_BIT));
}

static void
vibr_pulse_blocking(uint32_t ms)
{
	if (ms == 0) {
		(void)vibr_set_hw(false);
		return;
	}
	if (ms > 2000u) {
		ms = 2000u;
	}
	uint32_t my_seq = __atomic_add_fetch(&vibr_seq, 1u, __ATOMIC_SEQ_CST);
	if (vibr_set_hw(true)) {
		uint32_t left = ms;
		while (left > 0 && __atomic_load_n(&vibr_seq, __ATOMIC_SEQ_CST) == my_seq) {
			uint32_t step = left > 10u ? 10u : left;
			delay_for_interval(step, NSEC_PER_MSEC);
			left -= step;
		}
		if (__atomic_load_n(&vibr_seq, __ATOMIC_SEQ_CST) == my_seq) {
			(void)vibr_set_hw(false);
		}
	}
}

static void
vibr_boot_thread(void *arg, __unused wait_result_t wr)
{
	uint32_t ms = (uint32_t)(uintptr_t)arg;
	vibr_pulse_blocking(ms);
	thread_terminate(current_thread());
}

static int
sysctl_vibr(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int val = 0, err;

	err = sysctl_handle_int(oidp, &val, 0, req);
	if (err || !req->newptr || !vibr_ready) {
		return err;
	}
	if (val <= 0) {
		__atomic_add_fetch(&vibr_seq, 1u, __ATOMIC_SEQ_CST);
		(void)vibr_set_hw(false);
	} else {
		uint32_t ms = val > 2000 ? 2000u : (uint32_t)val;
		thread_t th;
		if (kernel_thread_start(vibr_boot_thread, (void *)(uintptr_t)ms, &th) == KERN_SUCCESS) {
			thread_deallocate(th);
		}
	}
	return 0;
}

static int
sysctl_vibr_vol(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int val = vibr_vol_sel, err;

	err = sysctl_handle_int(oidp, &val, 0, req);
	if (err || !req->newptr) {
		return err;
	}
	if (val < 0 || val > 0x0d) {
		return EINVAL;
	}
	vibr_vol_sel = val;
	return 0;
}

SYSCTL_DECL(_kern_redwood);
SYSCTL_PROC(_kern_redwood, OID_AUTO, vibr, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_vibr, "I", "MT6359 vibrator pulse ms (0 stops)");
SYSCTL_PROC(_kern_redwood, OID_AUTO, vibr_vol, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_vibr_vol, "I", "MT6359 RG_VIBR_VOSEL (0..13, default 11=3.0V)");

void redwood_vibr_init(void);

void
redwood_vibr_init(void)
{
	uint32_t step = 1;
	uint16_t con0 = 0, ana0 = 0;

	(void)PE_parse_boot_argn("vibr_step", &step, sizeof(step));
	if (step == 0) {
		return;
	}
	vibr_pwrap = (volatile uint32_t *)ml_io_map(PWRAP_BASE, 0x1000u);
	if (vibr_pwrap == NULL) {
		redwood_keep("vibr: pwrap io_map failed");
		return;
	}
	if (!vibr_pmic_read(MT6359_LDO_VIBR_CON0, &con0) || !vibr_pmic_read(MT6359_VIBR_ANA_CON0, &ana0)) {
		redwood_keep("vibr: MT6359 read failed");
		return;
	}
	vibr_ready = true;
	redwood_keep("vibr: MT6359 ready con0=%#x ana0=%#x vol_sel=%#x", con0, ana0, vibr_vol_sel);

	/* Crisp 35 ms welcome haptic buzz on boot */
	thread_t th;
	if (kernel_thread_start(vibr_boot_thread, (void *)(uintptr_t)35u, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
