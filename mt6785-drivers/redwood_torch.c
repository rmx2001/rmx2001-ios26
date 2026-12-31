/*
 * MT6360 rear LED torch / flashlight driver for Realme 6 (RMX2001 / MT6785T).
 *
 * Verified against RMX2001 live DT (i2c5@11016000: scl=GPIO28, sda=GPIO29, subpmic@0x34)
 * and realme-mt6785-devs/android_kernel_realme_mt6785:
 *   include/linux/mfd/mt6360-private.h
 *   drivers/misc/mediatek/pmic/mt6360/inc/mt6360_pmu_fled.h
 *   drivers/misc/mediatek/pmic/mt6360/pmu/mt6360_pmu_fled.c
 *
 * Safety:
 *   - Verifies MT6360_PMU_DEV_INFO (0x00) upper nibble == 0x50 before writing anything.
 *   - Only exposes TORCH mode (never sets MT6360_FL_STROBE_MASK bit 2).
 *   - Hard-clamps torch level to 0..15 (25 mA .. 212.5 mA per LED).
 *   - Stays OFF at boot unless torch_boot=<level> is explicitly passed.
 *
 * Sysctls:
 *   kern.redwood.torch      (RW int): 0=off, 1..15=torch brightness
 *   kern.redwood.mt6360_id  (RD string): chip DEV_INFO + FLED status snapshot
 */
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void redwood_keep(const char *format, ...) __printflike(1, 2);
extern void delay(int usec);

#define GPIO_BASE               0x10005000ULL
#define PIN_I2C5_SCL            28u
#define PIN_I2C5_SDA            29u

#define MT6360_PMU_ADDR         0x34u
#define MT6360_PMU_DEV_INFO     0x00u
#define MT6360_PMU_FLED1_TOR    0x75u
#define MT6360_PMU_FLED2_TOR    0x79u
#define MT6360_PMU_FLED_EN      0x7Eu
#define MT6360_PMU_FLED_STAT1   0xE9u
#define MT6360_PMU_FLED_STAT2   0xEAu

#define MT6360_FL_TORCH_MASK    (1u << 3)
#define MT6360_FL_STROBE_MASK   (1u << 2)
#define MT6360_FLCS1_EN_MASK    (1u << 1)
#define MT6360_FLCS2_EN_MASK    (1u << 0)

static volatile uint32_t *t_gpio;
static bool torch_present;
static uint8_t torch_dev_info;
static uint8_t torch_stat1;
static uint8_t torch_stat2;
static int torch_level;

static inline uint32_t
tg_rd(uint32_t off)
{
	return t_gpio[off / 4];
}

static inline void
tg_wr(uint32_t off, uint32_t val)
{
	t_gpio[off / 4] = val;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
tg_mode_set(unsigned pin, uint32_t mode)
{
	uint32_t off = 0x300u + 0x10u * (pin / 8u);
	uint32_t sh = 4u * (pin % 8u);
	tg_wr(off, (tg_rd(off) & ~(0xFu << sh)) | (mode << sh));
}

static uint32_t
tg_mode_get(unsigned pin)
{
	return (tg_rd(0x300u + 0x10u * (pin / 8u)) >> (4u * (pin % 8u))) & 0xFu;
}

static void
tg_od(unsigned pin, bool high)
{
	uint32_t bank = 0x10u * (pin / 32u);
	uint32_t bit = 1u << (pin % 32u);
	if (high) {
		tg_wr(0x008u + bank, bit); /* DIR_CLR -> input (pulled high) */
	} else {
		tg_wr(0x108u + bank, bit); /* DOUT_CLR -> 0 */
		tg_wr(0x004u + bank, bit); /* DIR_SET -> drive low */
	}
}

static bool
tg_in(unsigned pin)
{
	return ((tg_rd(0x200u + 0x10u * (pin / 32u)) >> (pin % 32u)) & 1u) != 0;
}

static void
i2c5_half(void)
{
	delay(5);
}

static void
i2c5_start(void)
{
	tg_od(PIN_I2C5_SDA, true);
	tg_od(PIN_I2C5_SCL, true);
	i2c5_half();
	tg_od(PIN_I2C5_SDA, false);
	i2c5_half();
	tg_od(PIN_I2C5_SCL, false);
	i2c5_half();
}

static void
i2c5_stop(void)
{
	tg_od(PIN_I2C5_SDA, false);
	i2c5_half();
	tg_od(PIN_I2C5_SCL, true);
	i2c5_half();
	tg_od(PIN_I2C5_SDA, true);
	i2c5_half();
}

static bool
i2c5_bit(bool out)
{
	bool in;
	tg_od(PIN_I2C5_SDA, out);
	i2c5_half();
	tg_od(PIN_I2C5_SCL, true);
	for (unsigned s = 0; !tg_in(PIN_I2C5_SCL) && s < 100; s++) {
		i2c5_half();
	}
	i2c5_half();
	in = tg_in(PIN_I2C5_SDA);
	tg_od(PIN_I2C5_SCL, false);
	return in;
}

static bool
i2c5_wr_byte(uint8_t b)
{
	for (int i = 7; i >= 0; i--) {
		(void)i2c5_bit(((b >> i) & 1u) != 0);
	}
	return !i2c5_bit(true);
}

static uint8_t
i2c5_rd_byte(bool ack)
{
	uint8_t b = 0;
	for (int i = 7; i >= 0; i--) {
		b = (uint8_t)((b << 1) | (i2c5_bit(true) ? 1u : 0u));
	}
	(void)i2c5_bit(!ack);
	return b;
}

static bool
mt6360_rd(uint8_t reg, uint8_t *val)
{
	uint32_t m_scl = tg_mode_get(PIN_I2C5_SCL), m_sda = tg_mode_get(PIN_I2C5_SDA);
	bool ok = false;

	tg_mode_set(PIN_I2C5_SCL, 0);
	tg_mode_set(PIN_I2C5_SDA, 0);
	i2c5_start();
	if (i2c5_wr_byte((uint8_t)(MT6360_PMU_ADDR << 1)) && i2c5_wr_byte(reg)) {
		i2c5_start();
		if (i2c5_wr_byte((uint8_t)((MT6360_PMU_ADDR << 1) | 1u))) {
			*val = i2c5_rd_byte(false);
			ok = true;
		}
	}
	i2c5_stop();
	tg_mode_set(PIN_I2C5_SCL, m_scl);
	tg_mode_set(PIN_I2C5_SDA, m_sda);
	return ok;
}

static bool
mt6360_wr(uint8_t reg, uint8_t val)
{
	uint32_t m_scl = tg_mode_get(PIN_I2C5_SCL), m_sda = tg_mode_get(PIN_I2C5_SDA);
	bool ok = false;

	tg_mode_set(PIN_I2C5_SCL, 0);
	tg_mode_set(PIN_I2C5_SDA, 0);
	i2c5_start();
	if (i2c5_wr_byte((uint8_t)(MT6360_PMU_ADDR << 1)) && i2c5_wr_byte(reg) && i2c5_wr_byte(val)) {
		ok = true;
	}
	i2c5_stop();
	tg_mode_set(PIN_I2C5_SCL, m_scl);
	tg_mode_set(PIN_I2C5_SDA, m_sda);
	return ok;
}

static bool
torch_apply(int level)
{
	uint8_t en = 0;

	if (!torch_present) {
		return false;
	}
	if (level < 0) {
		level = 0;
	}
	if (level > 15) {
		level = 15;
	}
	if (!mt6360_rd(MT6360_PMU_FLED_EN, &en)) {
		return false;
	}
	en &= (uint8_t)~(MT6360_FL_STROBE_MASK | MT6360_FL_TORCH_MASK | MT6360_FLCS1_EN_MASK | MT6360_FLCS2_EN_MASK);
	if (level == 0) {
		if (!mt6360_wr(MT6360_PMU_FLED_EN, en)) {
			return false;
		}
		torch_level = 0;
		return true;
	}
	uint8_t cur = (uint8_t)level; /* 25 mA + cur * 12.5 mA */
	if (!mt6360_wr(MT6360_PMU_FLED1_TOR, cur) || !mt6360_wr(MT6360_PMU_FLED2_TOR, cur)) {
		return false;
	}
	en |= (uint8_t)(MT6360_FL_TORCH_MASK | MT6360_FLCS1_EN_MASK | MT6360_FLCS2_EN_MASK);
	if (!mt6360_wr(MT6360_PMU_FLED_EN, en)) {
		return false;
	}
	torch_level = level;
	return true;
}

static int
sysctl_torch(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int val = torch_level, err;

	err = sysctl_handle_int(oidp, &val, 0, req);
	if (err || !req->newptr) {
		return err;
	}
	if (!torch_present) {
		return ENXIO;
	}
	if (!torch_apply(val)) {
		return EIO;
	}
	return 0;
}

static int
sysctl_mt6360_id(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char buf[96];
	snprintf(buf, sizeof(buf), "present=%d dev_info=%#x stat1=%#x stat2=%#x level=%d",
	    torch_present ? 1 : 0, torch_dev_info, torch_stat1, torch_stat2, torch_level);
	return SYSCTL_OUT(req, buf, strlen(buf) + 1);
}

SYSCTL_DECL(_kern_redwood);
SYSCTL_PROC(_kern_redwood, OID_AUTO, torch, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_torch, "I", "MT6360 rear LED torch level (0=off, 1..15)");
SYSCTL_PROC(_kern_redwood, OID_AUTO, mt6360_id, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_mt6360_id, "A", "MT6360 PMU DEV_INFO and FLED status");

void redwood_torch_quiesce(void);

void
redwood_torch_quiesce(void)
{
	if (torch_present && torch_level != 0) {
		(void)torch_apply(0);
	}
}

void redwood_torch_init(void);

void
redwood_torch_init(void)
{
	static bool torch_inited;
	uint32_t step = 1, boot_lvl = 0;

	if (torch_inited) {
		return;
	}
	torch_inited = true;

	(void)PE_parse_boot_argn("torch_step", &step, sizeof(step));
	if (step == 0) {
		return;
	}
	t_gpio = (volatile uint32_t *)ml_io_map(GPIO_BASE, 0x1000u);
	if (t_gpio == NULL) {
		redwood_keep("torch: gpio io_map failed");
		return;
	}
	if (!mt6360_rd(MT6360_PMU_DEV_INFO, &torch_dev_info)) {
		redwood_keep("torch: MT6360 I2C5(28/29) 0x34 no ACK");
		return;
	}
	(void)mt6360_rd(MT6360_PMU_FLED_STAT1, &torch_stat1);
	(void)mt6360_rd(MT6360_PMU_FLED_STAT2, &torch_stat2);
	torch_present = ((torch_dev_info & 0xF0u) == 0x50u);
	redwood_keep("torch: MT6360 dev_info=%#x rev=%u present=%d stat=%#x/%#x",
	    torch_dev_info, torch_dev_info & 0x0Fu, torch_present ? 1 : 0, torch_stat1, torch_stat2);

	if (torch_present && PE_parse_boot_argn("torch_boot", &boot_lvl, sizeof(boot_lvl)) && boot_lvl > 0) {
		(void)torch_apply((int)boot_lvl);
	}
}
