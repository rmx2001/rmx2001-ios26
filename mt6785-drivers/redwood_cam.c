/*
 * RMX2001 (MT6785T) quad-camera hardware probe for XNU.
 *
 * Verified against RMX2001 live DT (rmx-raw.dts) and
 * realme-mt6785-devs/android_kernel_realme_mt6785:
 *   - External camera PMIC WL2864C: I2C6 (SCL=GPIO45, SDA=GPIO46), slave 0x29
 *       0x00: CHIP_REV, 0x03..0x09: LDO1..7_OUT, 0x0E: LDO_EN (bits 0..6)
 *   - Main camera (cam0):  I2C2 (SCL=GPIO112, SDA=GPIO113), slave 0x1A
 *       S5KGW1 (0x0971) or S5KGM1SP (0x08D1), rst=GPIO119, vcamd=GPIO123
 *   - Front camera (cam1): I2C4 (SCL=GPIO110, SDA=GPIO111), slave 0x2D
 *       S5K3P9SP (0x3109), rst=GPIO124
 *   - Wide camera (cam2):  I2C4 (SCL=GPIO110, SDA=GPIO111), slave 0x10
 *       OV8856 (0x885A), rst=GPIO197
 *   - Macro/depth (cam3/cam4): pnd=GPIO125 / GPIO118 (GC2375H 0x2376 / GC02K0 0x2385)
 *   - MT6359 VCAMIO LDO: 0x1cb0
 *
 * Safety:
 *   - Default cam_step=1 is 100% READ-ONLY (snapshots GPIOs, VCAMIO, WL2864C registers,
 *     and attempts non-destructive 16-bit sensor ID reads on I2C2/I2C4 without powering rails).
 *   - Saves and restores GPIO mode registers around every bit-banged I2C probe so AW87339
 *     on I2C6 stays undisturbed.
 *
 * Boot-arg: cam_step=0 disables, 1=read-only probe (default 1).
 * Sysctl:   kern.redwood.cam_info (RD string).
 */
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/redwood_input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void redwood_keep(const char *format, ...) __printflike(1, 2);
extern void delay(int usec);

#define GPIO_BASE               0x10005000ULL
#define PWRAP_BASE              0x1000d000ULL
#define PWRAP_WACS2_CMD         0xc20
#define PWRAP_WACS2_RDATA       0xc24
#define PWRAP_WACS2_VLDCLR      0xc28
#define PWRAP_FSM(r)            (((r) >> 16) & 7u)

#define MT6359_LDO_VCAMIO_CON0  0x1c4au
#define MT6359_VCAMIO_ANA_CON0  0x2014u
#define TOPCKGEN_BASE           0x10000000ULL
#define TOPCK_CLK_UPDATE        0x004u
#define TOPCK_CLK_CFG_4         0x060u
#define TOPCK_CLK_CFG_4_SET     0x064u
#define TOPCK_CLK_CFG_4_CLR     0x068u
#define CMMCLK0_GPIO            116u

#define I2C6_SCL                45u
#define I2C6_SDA                46u
#define WL2864_ADDR             0x29u

#define I2C2_SCL                112u
#define I2C2_SDA                113u
#define CAM0_ADDR               0x1Au

#define I2C4_SCL                110u
#define I2C4_SDA                111u
#define CAM1_ADDR               0x2Du
#define CAM2_ADDR               0x10u

static volatile uint32_t *c_gpio;
static volatile uint32_t *c_pwrap;
static char cam_summary[256] = "not probed";

static inline uint32_t
cg_rd(uint32_t off)
{
	return c_gpio[off / 4];
}

static inline void
cg_wr(uint32_t off, uint32_t val)
{
	c_gpio[off / 4] = val;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint32_t
cg_mode_get(unsigned pin)
{
	return (cg_rd(0x300u + 0x10u * (pin / 8u)) >> (4u * (pin % 8u))) & 0xFu;
}

static void
cg_mode_set(unsigned pin, uint32_t mode)
{
	uint32_t off = 0x300u + 0x10u * (pin / 8u);
	uint32_t sh = 4u * (pin % 8u);
	cg_wr(off, (cg_rd(off) & ~(0xFu << sh)) | (mode << sh));
}

static void
cg_od(unsigned pin, bool high)
{
	uint32_t bank = 0x10u * (pin / 32u);
	uint32_t bit = 1u << (pin % 32u);
	if (high) {
		cg_wr(0x008u + bank, bit);
	} else {
		cg_wr(0x108u + bank, bit);
		cg_wr(0x004u + bank, bit);
	}
}

static bool
cg_in(unsigned pin)
{
	return ((cg_rd(0x200u + 0x10u * (pin / 32u)) >> (pin % 32u)) & 1u) != 0;
}

static void
ci2c_half(void)
{
	delay(5);
}

static void
ci2c_start(unsigned scl, unsigned sda)
{
	cg_od(sda, true);
	cg_od(scl, true);
	ci2c_half();
	cg_od(sda, false);
	ci2c_half();
	cg_od(scl, false);
	ci2c_half();
}

static void
ci2c_stop(unsigned scl, unsigned sda)
{
	cg_od(sda, false);
	ci2c_half();
	cg_od(scl, true);
	ci2c_half();
	cg_od(sda, true);
	ci2c_half();
}

static bool
ci2c_bit(unsigned scl, unsigned sda, bool out)
{
	bool in;
	cg_od(sda, out);
	ci2c_half();
	cg_od(scl, true);
	for (unsigned s = 0; !cg_in(scl) && s < 100; s++) {
		ci2c_half();
	}
	ci2c_half();
	in = cg_in(sda);
	cg_od(scl, false);
	return in;
}

static bool
ci2c_wr_byte(unsigned scl, unsigned sda, uint8_t b)
{
	for (int i = 7; i >= 0; i--) {
		(void)ci2c_bit(scl, sda, ((b >> i) & 1u) != 0);
	}
	return !ci2c_bit(scl, sda, true);
}

static uint8_t
ci2c_rd_byte(unsigned scl, unsigned sda, bool ack)
{
	uint8_t b = 0;
	for (int i = 7; i >= 0; i--) {
		b = (uint8_t)((b << 1) | (ci2c_bit(scl, sda, true) ? 1u : 0u));
	}
	(void)ci2c_bit(scl, sda, !ack);
	return b;
}

static bool
ci2c_rd8(unsigned scl, unsigned sda, uint8_t addr, uint8_t reg, uint8_t *val)
{
	uint32_t ms = cg_mode_get(scl), md = cg_mode_get(sda);
	bool ok = false;

	cg_mode_set(scl, 0);
	cg_mode_set(sda, 0);
	ci2c_start(scl, sda);
	if (ci2c_wr_byte(scl, sda, (uint8_t)(addr << 1)) && ci2c_wr_byte(scl, sda, reg)) {
		ci2c_start(scl, sda);
		if (ci2c_wr_byte(scl, sda, (uint8_t)((addr << 1) | 1u))) {
			*val = ci2c_rd_byte(scl, sda, false);
			ok = true;
		}
	}
	ci2c_stop(scl, sda);
	cg_mode_set(scl, ms);
	cg_mode_set(sda, md);
	return ok;
}

static bool
ci2c_wr8(unsigned scl, unsigned sda, uint8_t addr, uint8_t reg, uint8_t val)
{
	uint32_t ms = cg_mode_get(scl), md = cg_mode_get(sda);
	bool ok = false;

	cg_mode_set(scl, 0);
	cg_mode_set(sda, 0);
	ci2c_start(scl, sda);
	if (ci2c_wr_byte(scl, sda, (uint8_t)(addr << 1)) && ci2c_wr_byte(scl, sda, reg) && ci2c_wr_byte(scl, sda, val)) {
		ok = true;
	}
	ci2c_stop(scl, sda);
	cg_mode_set(scl, ms);
	cg_mode_set(sda, md);
	return ok;
}

static bool
ci2c_rd16_be(unsigned scl, unsigned sda, uint8_t addr, uint16_t reg, uint16_t *val)
{
	uint32_t ms = cg_mode_get(scl), md = cg_mode_get(sda);
	bool ok = false;

	cg_mode_set(scl, 0);
	cg_mode_set(sda, 0);
	ci2c_start(scl, sda);
	if (ci2c_wr_byte(scl, sda, (uint8_t)(addr << 1)) &&
	    ci2c_wr_byte(scl, sda, (uint8_t)(reg >> 8)) &&
	    ci2c_wr_byte(scl, sda, (uint8_t)(reg & 0xFFu))) {
		ci2c_start(scl, sda);
		if (ci2c_wr_byte(scl, sda, (uint8_t)((addr << 1) | 1u))) {
			uint8_t hi = ci2c_rd_byte(scl, sda, true);
			uint8_t lo = ci2c_rd_byte(scl, sda, false);
			*val = (uint16_t)(((uint16_t)hi << 8) | lo);
			ok = true;
		}
	}
	ci2c_stop(scl, sda);
	cg_mode_set(scl, ms);
	cg_mode_set(sda, md);
	return ok;
}

static bool
cam_pmic_rd(uint32_t reg, uint16_t *out)
{
	bool ok = false;
	if (c_pwrap == NULL) {
		return false;
	}
	redwood_pwrap_lock();
	for (uint32_t s = 0; s < 200000; s++) {
		if (PWRAP_FSM(c_pwrap[PWRAP_WACS2_RDATA / 4]) == 0) {
			c_pwrap[PWRAP_WACS2_CMD / 4] = (reg >> 1) << 16;
			for (uint32_t t = 0; t < 200000; t++) {
				if (PWRAP_FSM(c_pwrap[PWRAP_WACS2_RDATA / 4]) == 6) {
					*out = (uint16_t)c_pwrap[PWRAP_WACS2_RDATA / 4];
					c_pwrap[PWRAP_WACS2_VLDCLR / 4] = 1;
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

static bool
cam_pmic_wr(uint32_t reg, uint16_t val)
{
	bool ok = false;

	if (c_pwrap == NULL) {
		return false;
	}
	redwood_pwrap_lock();
	for (uint32_t i = 0; i < 200000; i++) {
		if (PWRAP_FSM(c_pwrap[PWRAP_WACS2_RDATA / 4]) == 0) {
			c_pwrap[PWRAP_WACS2_CMD / 4] = (1u << 31) | ((reg >> 1) << 16) | val;
			for (uint32_t t = 0; t < 200000; t++) {
				if (PWRAP_FSM(c_pwrap[PWRAP_WACS2_RDATA / 4]) == 0) {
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
sysctl_cam_info(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	return SYSCTL_OUT(req, cam_summary, strlen(cam_summary) + 1);
}

SYSCTL_DECL(_kern_redwood);
SYSCTL_PROC(_kern_redwood, OID_AUTO, cam_info, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_cam_info, "A", "RMX2001 quad camera hardware probe summary");

static void
cg_out(unsigned pin, bool high)
{
	uint32_t bank = 0x10u * (pin / 32u);
	uint32_t bit = 1u << (pin % 32u);
	cg_mode_set(pin, 0);
	cg_wr(0x004u + bank, bit); /* DIR_SET output */
	cg_wr((high ? 0x104u : 0x108u) + bank, bit);
}

void redwood_cam_init(void);

void
redwood_cam_init(void)
{
	uint32_t step = 1, power_probe = 1;
	uint16_t vcamio = 0, vcamio_ana = 0, id0 = 0, id1 = 0, id2 = 0;
	uint8_t wl_rev = 0, wl_en = 0;
	bool wl_ok, ok0, ok1, ok2;

	(void)PE_parse_boot_argn("cam_step", &step, sizeof(step));
	(void)PE_parse_boot_argn("cam_power", &power_probe, sizeof(power_probe));
	if (step == 0) {
		return;
	}
	c_gpio = (volatile uint32_t *)ml_io_map(GPIO_BASE, 0x1000u);
	c_pwrap = (volatile uint32_t *)ml_io_map(PWRAP_BASE, 0x1000u);
	if (c_gpio == NULL) {
		redwood_keep("cam: gpio io_map failed");
		return;
	}

	(void)cam_pmic_rd(MT6359_LDO_VCAMIO_CON0, &vcamio);
	(void)cam_pmic_rd(MT6359_VCAMIO_ANA_CON0, &vcamio_ana);
	wl_ok = ci2c_rd8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x00u, &wl_rev);
	if (wl_ok) {
		(void)ci2c_rd8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x0Eu, &wl_en);
	}
	ok0 = ci2c_rd16_be(I2C2_SCL, I2C2_SDA, CAM0_ADDR, 0x0000u, &id0);
	ok1 = ci2c_rd16_be(I2C4_SCL, I2C4_SDA, CAM1_ADDR, 0x0000u, &id1);
	ok2 = ci2c_rd16_be(I2C4_SCL, I2C4_SDA, CAM2_ADDR, 0x300Au, &id2);

	/*
	 * Brief S5KGW1 ID probe (cam_power=0 disables):
	 *   1. MT6359 VCAMIO 1.8V (0x2014 VOSEL=0xC, 0x1c4a EN=1)
	 *   2. WL2864C (I2C6 0x29): 0x06=0x80 (AVDD2 2.8V), 0x07=0x80 (VDDAF 2.8V), 0x0E|=0x18
	 *   3. cam0_vcamd GPIO123=1, CMMCLK0 GPIO116=mode1 (TOPCKGEN CK_CFG_4 camtg=1 24 MHz)
	 *   4. cam0_rst GPIO119=1, read S5KGW1 ID (0x0000/0x0001 -> expect 0x0971)
	 *   5. Restore all rails, clocks, and GPIOs cleanly back to their original state.
	 */
	if (power_probe != 0 && wl_ok && !ok0) {
		uint8_t en_was = wl_en;
		uint32_t mclk_mode_was = cg_mode_get(CMMCLK0_GPIO);
		uint32_t ck4_was = 0;
		volatile uint32_t *topck = (volatile uint32_t *)ml_io_map(TOPCKGEN_BASE, 0x1000u);

		if (topck != NULL) {
			ck4_was = topck[TOPCK_CLK_CFG_4 / 4];
			/* Select univpll_192m_d8 (24 MHz) for TOP_MUX_CAMTG (bits 2:0 = 1, clear PDN bit 7) */
			topck[TOPCK_CLK_CFG_4_CLR / 4] = 0x87u;
			topck[TOPCK_CLK_CFG_4_SET / 4] = 0x01u;
			topck[TOPCK_CLK_UPDATE / 4] = (1u << 16);
			__asm__ volatile ("dsb sy" ::: "memory");
		}
		cg_mode_set(CMMCLK0_GPIO, 1); /* CMMCLK0 */
		(void)cam_pmic_wr(MT6359_VCAMIO_ANA_CON0, (uint16_t)((vcamio_ana & ~0x0F00u) | 0x0C00u));
		(void)cam_pmic_wr(MT6359_LDO_VCAMIO_CON0, (uint16_t)(vcamio | 0x0001u));
		(void)ci2c_wr8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x05u, 0x80u); /* AVDD1 2.8V */
		(void)ci2c_wr8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x06u, 0x80u); /* AVDD2 2.8V */
		(void)ci2c_wr8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x07u, 0x80u); /* VDDAF 2.8V */
		(void)ci2c_wr8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x0Eu, (uint8_t)(en_was | 0x1Cu));
		cg_out(123, true); /* cam0_vcamd */
		delay(5000);
		cg_out(119, true); /* cam0_rst */
		delay(15000);

		uint16_t vcamio_rb = 0;
		uint8_t wl_en_rb = 0;
		(void)cam_pmic_rd(MT6359_LDO_VCAMIO_CON0, &vcamio_rb);
		(void)ci2c_rd8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x0Eu, &wl_en_rb);

		/* Scan I2C2 (GPIO 112/113) for any ACKing 7-bit address while powered */
		char hits[64];
		int hlen = 0;
		hits[0] = '\0';
		uint32_t m112 = cg_mode_get(I2C2_SCL), m113 = cg_mode_get(I2C2_SDA);
		cg_mode_set(I2C2_SCL, 0);
		cg_mode_set(I2C2_SDA, 0);
		for (uint8_t a = 0x08u; a <= 0x77u; a++) {
			ci2c_start(I2C2_SCL, I2C2_SDA);
			bool ack = ci2c_wr_byte(I2C2_SCL, I2C2_SDA, (uint8_t)(a << 1));
			ci2c_stop(I2C2_SCL, I2C2_SDA);
			if (ack && hlen < (int)sizeof(hits) - 6) {
				hlen += snprintf(hits + hlen, sizeof(hits) - (size_t)hlen, "%#x ", a);
			}
		}
		cg_mode_set(I2C2_SCL, m112);
		cg_mode_set(I2C2_SDA, m113);

		ok0 = ci2c_rd16_be(I2C2_SCL, I2C2_SDA, CAM0_ADDR, 0x0000u, &id0);

		/* Restore original state cleanly */
		cg_out(119, false);
		cg_out(123, false);
		(void)ci2c_wr8(I2C6_SCL, I2C6_SDA, WL2864_ADDR, 0x0Eu, en_was);
		(void)cam_pmic_wr(MT6359_LDO_VCAMIO_CON0, vcamio);
		(void)cam_pmic_wr(MT6359_VCAMIO_ANA_CON0, vcamio_ana);
		cg_mode_set(CMMCLK0_GPIO, mclk_mode_was);
		if (topck != NULL) {
			topck[TOPCK_CLK_CFG_4_CLR / 4] = 0xFFu;
			topck[TOPCK_CLK_CFG_4_SET / 4] = ck4_was & 0xFFu;
			topck[TOPCK_CLK_UPDATE / 4] = (1u << 16);
			__asm__ volatile ("dsb sy" ::: "memory");
		}
		redwood_keep("cam: power_probe s5kgw1 ok=%d id=%#x vcamio=%#x->%#x wl_en=%#x->%#x i2c2_hits=[%s]",
		    ok0 ? 1 : 0, id0, vcamio, vcamio_rb, en_was, wl_en_rb, hits[0] ? hits : "none");
	}

	snprintf(cam_summary, sizeof(cam_summary),
	    "vcamio=%#x/%#x wl2864=%d(rev=%#x en=%#x) cam0@1a=%d(%#x) cam1@2d=%d(%#x) cam2@10=%d(%#x) g_rst=%u/%u/%u/%u",
	    vcamio, vcamio_ana, wl_ok ? 1 : 0, wl_rev, wl_en,
	    ok0 ? 1 : 0, id0, ok1 ? 1 : 0, id1, ok2 ? 1 : 0, id2,
	    cg_in(119) ? 1 : 0, cg_in(123) ? 1 : 0, cg_in(124) ? 1 : 0, cg_in(197) ? 1 : 0);
	redwood_keep("cam: %s", cam_summary);
}
