/*
 * RMX2001 (MT6785T) misc hardware sensors & controls:
 *   1. MT6359 ACCDET 3.5 mm headphone jack detect (read-only):
 *        MT6359_ACCDET_CON26 = 0x26bc, EINT0_MEM_IN = bits [7:6]
 *   2. DISP_PWM0 (0x1100e000) hardware backlight snapshot + safe duty adjustment:
 *        Live Android max_brightness verified: 2047 (11-bit).
 *        Read-only snapshot at boot; writes allowed via kern.redwood.backlight
 *        only if the register block looks active (EN bit 0 == 1) and clamped >= 10%.
 *   3. therm_ctrl@1100b000 read-only snapshot for MT6785 thermal bring-up.
 *
 * Sysctls:
 *   kern.redwood.headset    (RD string): jack state & raw ACCDET_CON26
 *   kern.redwood.backlight  (RW int):    duty percentage (10..100)
 *   kern.redwood.hw_info    (RD string): snapshot of DISP_PWM0 + ACCDET + therm_ctrl
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/redwood_input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void redwood_keep(const char *format, ...) __printflike(1, 2);

#define PWRAP_BASE              0x1000d000ULL
#define PWRAP_WACS2_CMD         0xc20
#define PWRAP_WACS2_RDATA       0xc24
#define PWRAP_WACS2_VLDCLR      0xc28
#define PWRAP_FSM(r)            (((r) >> 16) & 7u)

#define MT6359_ACCDET_CON26     0x26bcu
#define ACCDET_EINT0_MEM_SHIFT  6u
#define ACCDET_EINT0_MEM_MASK   0x3u

#define DISP_PWM0_PHYS          0x1100e000u
#define DISP_PWM_EN_OFF         0x00u
#define DISP_PWM_COMMIT_OFF     0x08u
#define DISP_PWM_CON0_OFF       0x10u
#define DISP_PWM_CON1_OFF       0x14u

#define THERM_CTRL_PHYS         0x1100b000u

static volatile uint32_t *hw_pwrap;
static volatile uint32_t *hw_pwm;
static volatile uint32_t *hw_therm;
static bool hw_pwm_active;
static uint32_t hw_pwm_period = 1023u;

static bool
hw_pmic_read(uint32_t reg, uint16_t *out)
{
	bool ok = false;
	if (hw_pwrap == NULL) {
		return false;
	}
	redwood_pwrap_lock();
	for (uint32_t s = 0; s < 200000; s++) {
		if (PWRAP_FSM(hw_pwrap[PWRAP_WACS2_RDATA / 4]) == 0) {
			hw_pwrap[PWRAP_WACS2_CMD / 4] = (reg >> 1) << 16;
			for (uint32_t t = 0; t < 200000; t++) {
				if (PWRAP_FSM(hw_pwrap[PWRAP_WACS2_RDATA / 4]) == 6) {
					*out = (uint16_t)hw_pwrap[PWRAP_WACS2_RDATA / 4];
					hw_pwrap[PWRAP_WACS2_VLDCLR / 4] = 1;
					ok = true;
					break;
				}
			}
			break;
		}
	}
	redwood_pwrap_unlock();
	return ok;
}

static int
sysctl_headset(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	uint16_t con26 = 0;
	char buf[64];

	if (!hw_pmic_read(MT6359_ACCDET_CON26, &con26)) {
		return EIO;
	}
	uint32_t mem = (con26 >> ACCDET_EINT0_MEM_SHIFT) & ACCDET_EINT0_MEM_MASK;
	snprintf(buf, sizeof(buf), "eint0=%u raw=%#x %s", mem, con26, mem == 0 ? "unplugged" : "inserted");
	return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

static int
sysctl_backlight(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int pct = 0, err;

	if (hw_pwm != NULL && hw_pwm_active) {
		uint32_t con1 = hw_pwm[DISP_PWM_CON1_OFF / 4];
		uint32_t high = (con1 >> 16) & 0x1FFFu;
		uint32_t period = con1 & 0x3FFu;
		if (period > 0) {
			hw_pwm_period = period;
			pct = (int)((high * 100u + period / 2u) / period);
		}
	}
	err = sysctl_handle_int(oidp, &pct, 0, req);
	if (err || !req->newptr) {
		return err;
	}
	if (hw_pwm == NULL || !hw_pwm_active) {
		return ENXIO;
	}
	if (pct < 10) {
		pct = 10;
	}
	if (pct > 100) {
		pct = 100;
	}
	uint32_t new_high = ((uint32_t)pct * hw_pwm_period) / 100u;
	uint32_t con1 = hw_pwm[DISP_PWM_CON1_OFF / 4];
	hw_pwm[DISP_PWM_CON1_OFF / 4] = (con1 & ~0x1FFF0000u) | (new_high << 16);
	hw_pwm[DISP_PWM_COMMIT_OFF / 4] = 1u;
	hw_pwm[DISP_PWM_COMMIT_OFF / 4] = 0u;
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

static int
sysctl_hw_info(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	uint16_t con26 = 0;
	uint32_t en = 0, con0 = 0, con1 = 0, tm0 = 0, tmsr0 = 0;
	char buf[192];

	(void)hw_pmic_read(MT6359_ACCDET_CON26, &con26);
	if (hw_pwm != NULL) {
		en = hw_pwm[DISP_PWM_EN_OFF / 4];
		con0 = hw_pwm[DISP_PWM_CON0_OFF / 4];
		con1 = hw_pwm[DISP_PWM_CON1_OFF / 4];
	}
	if (hw_therm != NULL) {
		tm0 = hw_therm[0x00 / 4];
		tmsr0 = hw_therm[0x60 / 4];
	}
	snprintf(buf, sizeof(buf), "pwm en=%#x c0=%#x c1=%#x | accdet=%#x | therm ctl0=%#x msr0=%#x",
	    en, con0, con1, con26, tm0, tmsr0);
	return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

SYSCTL_DECL(_kern_redwood);
SYSCTL_PROC(_kern_redwood, OID_AUTO, headset, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_headset, "A", "MT6359 ACCDET 3.5mm jack state");
SYSCTL_PROC(_kern_redwood, OID_AUTO, pwm_backlight, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_backlight, "I", "MT6785 DISP_PWM0 backlight duty (10..100%)");
SYSCTL_PROC(_kern_redwood, OID_AUTO, hw_info, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_hw_info, "A", "MT6785 misc hardware snapshot");

void redwood_hw_init(void);

void
redwood_hw_init(void)
{
	uint16_t con26 = 0;

	hw_pwrap = (volatile uint32_t *)ml_io_map(PWRAP_BASE, 0x1000u);
	hw_pwm = (volatile uint32_t *)ml_io_map(DISP_PWM0_PHYS, 0x1000u);
	hw_therm = (volatile uint32_t *)ml_io_map(THERM_CTRL_PHYS, 0x1000u);

	if (hw_pmic_read(MT6359_ACCDET_CON26, &con26)) {
		redwood_keep("hw: ACCDET_CON26=%#x (eint0=%u)", con26,
		    (con26 >> ACCDET_EINT0_MEM_SHIFT) & ACCDET_EINT0_MEM_MASK);
	}
	if (hw_pwm != NULL) {
		uint32_t en = hw_pwm[DISP_PWM_EN_OFF / 4];
		uint32_t con0 = hw_pwm[DISP_PWM_CON0_OFF / 4];
		uint32_t con1 = hw_pwm[DISP_PWM_CON1_OFF / 4];
		uint32_t period = con1 & 0x3FFu;
		hw_pwm_active = ((en & 1u) != 0) && (period > 0);
		if (period > 0) {
			hw_pwm_period = period;
		}
		redwood_keep("hw: DISP_PWM0 en=%#x c0=%#x c1=%#x active=%d",
		    en, con0, con1, hw_pwm_active ? 1 : 0);
	}
	if (hw_therm != NULL) {
		redwood_keep("hw: therm_ctrl ctl0=%#x msr0=%#x msr1=%#x msr2=%#x",
		    hw_therm[0x00 / 4], hw_therm[0x60 / 4], hw_therm[0x64 / 4], hw_therm[0x68 / 4]);
	}
}
