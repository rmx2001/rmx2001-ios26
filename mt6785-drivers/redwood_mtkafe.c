/*
 * RMX2001 (MT6785T / Helio G90T) speaker audio driver:
 *   MT6785 AFE (0x11210000) DL2 -> ADDA (CH1/2 + CH3/4 3rd DAC)
 *     -> MT6359 codec (PWRAP) 3rd DAC -> Line-Out L (LOL)
 *     -> AW87339 PA (I2C6 0x58, SCL=GPIO45, SDA=GPIO46, RST=GPIO24) -> Speaker
 *
 * Boot-arg mtkafe=:
 *   1  read-only probe (SPM, clocks, AFE, MT6359, GPIOs)
 *   2  also probe AW87339 chip ID over bit-banged I2C6 (pulsing GPIO24)
 *   3  full power-up + MT6359 + AW87339 kspk init + 0.6s dual-tone chime via DL2 DMA
 *   4  same as 3, plus register live PCM sink with /dev/redwood-audio (48 kHz 16-bit stereo)
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/redwood_audio.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern pmap_t kernel_pmap;
extern uint64_t kvtophys(vm_offset_t va);
extern kern_return_t thread_terminate(thread_t thread);
extern void redwood_keep(const char *format, ...) __printflike(1, 2);
extern void redwood_pwrap_lock(void);
extern void redwood_pwrap_unlock(void);

/* redwood_audio_sink_t, redwood_audio_set_sink, redwood_audio_volume declared in sys/redwood_audio.h */

/* MT6785 physical bases */
#define TOPCKGEN_PHYS           0x10000000ULL
#define INFRACFG_AO_PHYS        0x10001000ULL
#define GPIO_PHYS               0x10005000ULL
#define SPM_PHYS                0x10006000ULL
#define APMIXED_PHYS            0x1000c000ULL
#define PWRAP_PHYS              0x1000d000ULL
#define AFE_PHYS                0x11210000ULL

/* SPM MTCMOS */
#define SPM_POWERON_CONFIG_EN   0x000
#define SPM_PWR_STATUS          0x160
#define SPM_PWR_STATUS_2ND      0x164
#define SPM_AUDIO_PWR_CON       0x31c
#define PWR_RST_B               (1u << 0)
#define PWR_ISO                 (1u << 1)
#define PWR_ON                  (1u << 2)
#define PWR_ON_2ND              (1u << 3)
#define PWR_CLK_DIS             (1u << 4)
#define AUDIO_SRAM_PDN          (1u << 8)
#define AUDIO_SRAM_PDN_ACK      (1u << 12)
#define AUDIO_PWR_STA_MASK      (1u << 24)
#define INFRA_TOPAXI_PROT_CLR   0x2a4
#define AUDIO_PROT_STEP1_0      (1u << 31)

/* INFRACFG_AO clock gates */
#define INFRA1_CG_CLR           0x08c
#define INFRA1_CG_STA           0x094
#define INFRA2_CG_CLR           0x0a8
#define INFRA2_CG_STA           0x0ac

/* TOPCKGEN muxes */
#define CK_CFG_UPDATE0          0x004
#define CK_CFG_UPDATE1          0x008
#define CK_CFG_6                0x080
#define CK_CFG_6_SET            0x084
#define CK_CFG_6_CLR            0x088
#define CK_CFG_10               0x0c0
#define CK_CFG_10_SET           0x0c4
#define CK_CFG_10_CLR           0x0c8
#define CK_CFG_11               0x0d0
#define CK_CFG_11_SET           0x0d4
#define CK_CFG_11_CLR           0x0d8

/* APMIXED APLL2 (196.608 MHz for 48 kHz family) */
#define APLL2_CON0              0x2d4
#define APLL2_CON1              0x2d8
#define APLL2_CON2              0x2dc
#define APLL2_PWR_CON0          0x2e4

/* MT6785 AFE registers */
#define AUDIO_TOP_CON0          0x0000
#define AUDIO_TOP_CON1          0x0004
#define AFE_DAC_CON0            0x0010
#define AFE_CONN3               0x002c
#define AFE_CONN4               0x0030
#define AFE_DL2_CON0            0x0068
#define AFE_DL2_BASE_MSB        0x006c
#define AFE_DL2_BASE            0x0070
#define AFE_DL2_CUR_MSB         0x0074
#define AFE_DL2_CUR             0x0078
#define AFE_DL2_END_MSB         0x007c
#define AFE_DL2_END             0x0080
#define AFE_ADDA_DL_SRC2_CON0   0x0108
#define AFE_ADDA_DL_SRC2_CON1   0x010c
#define AFE_ADDA_UL_DL_CON0     0x0124
#define AFE_ADDA_3RD_SDM_RST    0x018c
#define AFE_ADDA_3RD_DL_CON0    0x0190
#define AFE_ADDA_3RD_DL_CON1    0x0194
#define AFE_ADDA_3RD_PREDIS0    0x01a0
#define AFE_ADDA_3RD_PREDIS1    0x01a4
#define AFE_ADDA_3RD_SDM_DC     0x01b0
#define AFE_ADDA_3RD_SDM_TEST   0x01b4
#define AFE_ADDA_3RD_LCH_MON    0x01c4
#define AFE_ADDA_3RD_SDM_MON    0x01cc
#define AFE_ADDA_3RD_SDM_DITH   0x01d8
#define AFE_ADDA_PREDIS_CON0    0x0260
#define AFE_ADDA_PREDIS_CON1    0x0264
#define AFE_APLL2_TUNER_CFG     0x03f4
#define AFE_ADDA_DL_SDM_DC      0x0c50
#define AFE_ADDA_DL_SDM_RST     0x0c74
#define AFE_AUD_PAD_TOP         0x0e40
#define AFE_CONN52              0x0ed0
#define AFE_CONN53              0x0ed4

/* MT6785 general rate enum for 48 kHz (verified against mt6785_general_rate_transform) */
#define AFE_DL2_RATE_48K        10u
#define ADDA_DL_RATE_48K        8u
#define ADDA_DL_GAIN_NORMAL     0xf74fu

/* PWRAP WACS2 */
#define WACS2_CMD               0xc20
#define WACS2_RDATA             0xc24
#define WACS2_VLDCLR            0xc28
#define FSM(r)                  (((r) >> 16) & 7u)

/* MT6359 codec registers */
#define MT6359_SMT_CON1         0x0032
#define MT6359_DRV_CON3         0x003e
#define MT6359_GPIO_MODE2       0x00d8
#define MT6359_GPIO_MODE2_SET   0x00da
#define MT6359_GPIO_MODE2_CLR   0x00dc
#define MT6359_GPIO_MODE3       0x00de
#define MT6359_GPIO_MODE3_SET   0x00e0
#define MT6359_GPIO_MODE3_CLR   0x00e2
#define MT6359_DCXO_CW12        0x07a8
#define MT6359_LDO_VAUD18_CON0  0x1c98
#define MT6359_AUD_TOP_ID       0x2300
#define MT6359_AUD_TOP_CKPDN0   0x230c
#define MT6359_AFE_UL_DL_CON0   0x2388
#define MT6359_AFE_DL_SRC2_L    0x238a
#define MT6359_AFE_TOP_CON0     0x2394
#define MT6359_AUDIO_TOP_CON0   0x2396
#define MT6359_AFUNC_AUD_CON0   0x239a
#define MT6359_AFUNC_AUD_CON2   0x239e
#define MT6359_AFUNC_AUD_CON6   0x23a6
#define MT6359_AFUNC_AUD_CON9   0x23ac
#define MT6359_AFUNC_AUD_CON11  0x23b0
#define MT6359_AFE_SGEN_CFG0    0x23d8
#define MT6359_AFE_SGEN_CFG1    0x23da
#define MT6359_AFE_NCP_CFG0     0x24de
#define MT6359_AFE_NCP_CFG1     0x24e0
#define MT6359_AFE_NCP_CFG2     0x24e2
#define MT6359_AUDENC_ANA_CON23 0x2536
#define MT6359_AUDDEC_ANA_CON0  0x2588
#define MT6359_AUDDEC_ANA_CON7  0x2596
#define MT6359_AUDDEC_ANA_CON9  0x259a
#define MT6359_AUDDEC_ANA_CON11 0x259e
#define MT6359_AUDDEC_ANA_CON12 0x25a0
#define MT6359_AUDDEC_ANA_CON13 0x25a2
#define MT6359_AUDDEC_ANA_CON14 0x25a4
#define MT6359_ZCD_CON0         0x2608
#define MT6359_ZCD_CON1         0x260a

/* RMX2001 GPIOs */
#define PIN_AMP_RST             24u
#define PIN_I2C6_SCL            45u
#define PIN_I2C6_SDA            46u
#define PIN_AUD_MOSI2           143u
#define PIN_AUD_CLK_MOSI        189u
#define PIN_AUD_SYNC_MOSI       190u
#define PIN_AUD_DAT_MOSI0       191u
#define PIN_AUD_DAT_MOSI1       192u

#define DIR_REG(b)              (0x000 + 0x10 * (b))
#define DIR_SET(b)              (0x004 + 0x10 * (b))
#define DIR_CLR(b)              (0x008 + 0x10 * (b))
#define DOUT_SET(b)             (0x104 + 0x10 * (b))
#define DOUT_CLR(b)             (0x108 + 0x10 * (b))
#define DIN(b)                  (0x200 + 0x10 * (b))
#define MODE(p)                 (0x300 + 0x10 * ((p) / 8))

/* AW87339 I2C6 7-bit address + /vendor/firmware/aw87339_kspk.bin (28 B) */
#define AW87339_ADDR            0x58u
static const uint8_t aw87339_kspk_cfg[] = {
	0x01, 0x06, 0x02, 0xa3, 0x03, 0x05, 0x04, 0x05,
	0x05, 0x0c, 0x06, 0x0f, 0x07, 0x52, 0x08, 0x09,
	0x09, 0x08, 0x0a, 0x97, 0x62, 0x01, 0x63, 0x00,
	0x64, 0x00, 0x01, 0x0e,
};

/* DMA ring buffer: 64 KiB = 16384 stereo int16 frames (~341 ms @ 48 kHz) */
#define DMA_BYTES               (64u * 1024u)

static volatile uint32_t *pwrap;
static vm_offset_t gpio_base;
static vm_offset_t afe_base;
static uint32_t level;
static uint8_t *dma_va;
static uint64_t dma_pa;
static uint32_t write_pos;
static uint32_t sink_writes;
static uint32_t sink_frames;
static bool afe_running;
static bool amp_enabled;
static bool stop_feeder;
static uint32_t last_vol_gen;
static bool vol_muted;
static uint32_t vol_below;

static LCK_GRP_DECLARE(afe_lck_grp, "redwood_mtkafe");
static LCK_MTX_DECLARE(afe_lock, &afe_lck_grp);

static inline uint32_t rd(vm_offset_t base, uint32_t at) { return *(volatile uint32_t *)(base + at); }
static inline void wr(vm_offset_t base, uint32_t at, uint32_t v) { *(volatile uint32_t *)(base + at) = v; }

static void
spin_us(uint32_t us)
{
	uint64_t until;

	nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &until);
	until += mach_absolute_time();
	while (mach_absolute_time() < until) {
	}
}

static void
dcache_clean_range(const void *ptr, size_t len)
{
	uintptr_t start = (uintptr_t)ptr & ~(uintptr_t)63u;
	uintptr_t end = ((uintptr_t)ptr + len + 63u) & ~(uintptr_t)63u;

	for (uintptr_t a = start; a < end; a += 64u) {
		__asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
	}
	__asm__ volatile("dsb sy" ::: "memory");
}

static void
gpio_set_mode(unsigned pin, unsigned func)
{
	uint32_t shift = (pin % 8u) * 4u;
	uint32_t v = rd(gpio_base, MODE(pin));

	v = (v & ~(0xfu << shift)) | ((func & 0xfu) << shift);
	wr(gpio_base, MODE(pin), v);
}

static void
gpio_out(unsigned pin, bool high)
{
	uint32_t bank = pin / 32u, bit = 1u << (pin % 32u);

	gpio_set_mode(pin, 0);
	wr(gpio_base, high ? DOUT_SET(bank) : DOUT_CLR(bank), bit);
	wr(gpio_base, DIR_SET(bank), bit);
}

static void
i2c_line(unsigned pin, bool high)
{
	uint32_t bank = pin / 32u, bit = 1u << (pin % 32u);

	gpio_set_mode(pin, 0);
	if (high) {
		wr(gpio_base, DIR_CLR(bank), bit);
	} else {
		wr(gpio_base, DOUT_CLR(bank), bit);
		wr(gpio_base, DIR_SET(bank), bit);
	}
}

static bool
pin_level(unsigned pin)
{
	return (rd(gpio_base, DIN(pin / 32u)) & (1u << (pin % 32u))) != 0;
}

static void i2c_half(void) { spin_us(5); }

static void
i2c_start(void)
{
	i2c_line(PIN_I2C6_SDA, true); i2c_line(PIN_I2C6_SCL, true); i2c_half();
	i2c_line(PIN_I2C6_SDA, false); i2c_half();
	i2c_line(PIN_I2C6_SCL, false); i2c_half();
}

static void
i2c_stop(void)
{
	i2c_line(PIN_I2C6_SDA, false); i2c_half();
	i2c_line(PIN_I2C6_SCL, true); i2c_half();
	i2c_line(PIN_I2C6_SDA, true); i2c_half();
}

static bool
i2c_bit(bool out)
{
	bool in;

	i2c_line(PIN_I2C6_SDA, out); i2c_half();
	i2c_line(PIN_I2C6_SCL, true);
	for (unsigned s = 0; !pin_level(PIN_I2C6_SCL) && s < 100; s++) {
		i2c_half();
	}
	i2c_half();
	in = pin_level(PIN_I2C6_SDA);
	i2c_line(PIN_I2C6_SCL, false);
	return in;
}

static bool
i2c_write_byte(uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		(void)i2c_bit((byte >> bit) & 1u);
	}
	return !i2c_bit(true);
}

static uint8_t
i2c_read_byte(bool more)
{
	uint8_t byte = 0;

	for (int bit = 7; bit >= 0; bit--) {
		byte = (uint8_t)((byte << 1) | (i2c_bit(true) ? 1u : 0u));
	}
	(void)i2c_bit(!more);
	return byte;
}

static bool
i2c6_read_reg(uint8_t addr, uint8_t reg, uint8_t *val)
{
	bool ok = false;

	i2c_start();
	if (i2c_write_byte((uint8_t)(addr << 1)) && i2c_write_byte(reg)) {
		i2c_start();
		if (i2c_write_byte((uint8_t)((addr << 1) | 1u))) {
			*val = i2c_read_byte(false);
			ok = true;
		}
	}
	i2c_stop();
	return ok;
}

static bool
i2c6_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
	bool ok = false;

	i2c_start();
	if (i2c_write_byte((uint8_t)(addr << 1)) && i2c_write_byte(reg) && i2c_write_byte(val)) {
		ok = true;
	}
	i2c_stop();
	return ok;
}

struct i2c6_saved {
	uint32_t scl_mode, sda_mode, scl_dir, sda_dir;
};

static bool
i2c6_acquire(struct i2c6_saved *sv)
{
	sv->scl_mode = rd(gpio_base, MODE(PIN_I2C6_SCL));
	sv->sda_mode = rd(gpio_base, MODE(PIN_I2C6_SDA));
	sv->scl_dir = rd(gpio_base, DIR_REG(PIN_I2C6_SCL / 32u));
	sv->sda_dir = rd(gpio_base, DIR_REG(PIN_I2C6_SDA / 32u));
	i2c_line(PIN_I2C6_SDA, true);
	i2c_line(PIN_I2C6_SCL, true);
	i2c_half();
	if (!pin_level(PIN_I2C6_SDA) || !pin_level(PIN_I2C6_SCL)) {
		redwood_keep("mtkafe: I2C6 stuck (SDA %d SCL %d)", pin_level(PIN_I2C6_SDA), pin_level(PIN_I2C6_SCL));
		wr(gpio_base, MODE(PIN_I2C6_SCL), sv->scl_mode);
		wr(gpio_base, MODE(PIN_I2C6_SDA), sv->sda_mode);
		wr(gpio_base, DIR_REG(PIN_I2C6_SCL / 32u), sv->scl_dir);
		wr(gpio_base, DIR_REG(PIN_I2C6_SDA / 32u), sv->sda_dir);
		return false;
	}
	return true;
}

static void
i2c6_release(const struct i2c6_saved *sv)
{
	wr(gpio_base, MODE(PIN_I2C6_SCL), sv->scl_mode);
	wr(gpio_base, MODE(PIN_I2C6_SDA), sv->sda_mode);
	wr(gpio_base, DIR_REG(PIN_I2C6_SCL / 32u), sv->scl_dir);
	wr(gpio_base, DIR_REG(PIN_I2C6_SDA / 32u), sv->sda_dir);
}

static void
aw87339_hw_on(void)
{
	gpio_out(PIN_AMP_RST, false);
	delay_for_interval(2, NSEC_PER_MSEC);
	gpio_out(PIN_AMP_RST, true);
	delay_for_interval(2, NSEC_PER_MSEC);
}

static void
aw87339_hw_off(void)
{
	gpio_out(PIN_AMP_RST, false);
	delay_for_interval(1, NSEC_PER_MSEC);
}

static void
aw87339_probe_or_enable(bool enable)
{
	struct i2c6_saved sv;
	uint8_t id = 0xff, r01 = 0xff;
	unsigned ok_cnt = 0;

	aw87339_hw_on();
	if (!i2c6_acquire(&sv)) {
		if (!enable) {
			aw87339_hw_off();
		}
		return;
	}
	if (i2c6_read_reg(AW87339_ADDR, 0x00, &id)) {
		redwood_keep("mtkafe: AW87339 id(0x00)=%#04x", id);
	} else {
		redwood_keep("mtkafe: AW87339 did not ACK read on I2C6 (0x58)");
	}
	if (enable) {
		for (unsigned i = 0; i < sizeof(aw87339_kspk_cfg); i += 2) {
			if (i2c6_write_reg(AW87339_ADDR, aw87339_kspk_cfg[i], aw87339_kspk_cfg[i + 1])) {
				ok_cnt++;
			}
		}
		(void)i2c6_read_reg(AW87339_ADDR, 0x01, &r01);
		redwood_keep("mtkafe: AW87339 kspk %u/%u reg01=%#04x", ok_cnt,
		    (unsigned)(sizeof(aw87339_kspk_cfg) / 2u), r01);
		amp_enabled = (ok_cnt > 0);
	} else {
		i2c6_release(&sv);
		aw87339_hw_off();
		return;
	}
	i2c6_release(&sv);
}

/* ---- PWRAP / MT6359 helpers ---- */
static bool
pwrap_wait(uint32_t state)
{
	for (uint32_t spin = 0; spin < 200000; spin++) {
		if (FSM(pwrap[WACS2_RDATA / 4]) == state) {
			return true;
		}
	}
	return false;
}

static bool
pmic_read(uint32_t reg, uint16_t *value)
{
	bool ok = false;

	redwood_pwrap_lock();
	if (pwrap_wait(0)) {
		pwrap[WACS2_CMD / 4] = (reg >> 1) << 16;
		if (pwrap_wait(6)) {
			*value = (uint16_t)pwrap[WACS2_RDATA / 4];
			pwrap[WACS2_VLDCLR / 4] = 1;
			ok = true;
		}
	}
	redwood_pwrap_unlock();
	return ok;
}

static bool
pmic_write(uint32_t reg, uint16_t value)
{
	bool ok = false;

	redwood_pwrap_lock();
	if (pwrap_wait(0)) {
		pwrap[WACS2_CMD / 4] = (1u << 31) | ((reg >> 1) << 16) | value;
		if (pwrap_wait(0)) {
			ok = true;
		}
	}
	redwood_pwrap_unlock();
	return ok;
}

static bool
pmic_update(uint32_t reg, uint16_t mask, uint16_t val)
{
	uint16_t cur = 0;

	if (!pmic_read(reg, &cur)) {
		return false;
	}
	return pmic_write(reg, (uint16_t)((cur & ~mask) | (val & mask)));
}

static void
say_pmic(const char *name, uint32_t reg)
{
	uint16_t v = 0;

	if (pmic_read(reg, &v)) {
		redwood_keep("mtkafe: MT6359 %s(%#x)=%#06x", name, reg, v);
	} else {
		redwood_keep("mtkafe: MT6359 %s(%#x)=ERR", name, reg);
	}
}

/* ---- Stage 1: SPM MTCMOS + clocks ---- */
static bool
spm_audio_power_on(vm_offset_t spm, vm_offset_t infra)
{
	uint32_t v;

	wr(spm, SPM_POWERON_CONFIG_EN, 0x0b160001u);
	wr(spm, SPM_AUDIO_PWR_CON, rd(spm, SPM_AUDIO_PWR_CON) | PWR_ON);
	wr(spm, SPM_AUDIO_PWR_CON, rd(spm, SPM_AUDIO_PWR_CON) | PWR_ON_2ND);
	for (unsigned i = 0; i < 2000; i++) {
		if (((rd(spm, SPM_PWR_STATUS) & AUDIO_PWR_STA_MASK) == AUDIO_PWR_STA_MASK) &&
		    ((rd(spm, SPM_PWR_STATUS_2ND) & AUDIO_PWR_STA_MASK) == AUDIO_PWR_STA_MASK)) {
			break;
		}
		spin_us(10);
	}
	v = rd(spm, SPM_AUDIO_PWR_CON);
	wr(spm, SPM_AUDIO_PWR_CON, v & ~PWR_CLK_DIS);
	v = rd(spm, SPM_AUDIO_PWR_CON);
	wr(spm, SPM_AUDIO_PWR_CON, v & ~PWR_ISO);
	v = rd(spm, SPM_AUDIO_PWR_CON);
	wr(spm, SPM_AUDIO_PWR_CON, v | PWR_RST_B);
	v = rd(spm, SPM_AUDIO_PWR_CON);
	wr(spm, SPM_AUDIO_PWR_CON, v & ~AUDIO_SRAM_PDN);
	for (unsigned i = 0; i < 2000; i++) {
		if ((rd(spm, SPM_AUDIO_PWR_CON) & AUDIO_SRAM_PDN_ACK) == 0) {
			break;
		}
		spin_us(10);
	}
	wr(infra, INFRA_TOPAXI_PROT_CLR, AUDIO_PROT_STEP1_0);
	uint32_t st = rd(spm, SPM_PWR_STATUS);
	uint32_t st2 = rd(spm, SPM_PWR_STATUS_2ND);
	uint32_t pc = rd(spm, SPM_AUDIO_PWR_CON);
	redwood_keep("mtkafe: SPM AUDIO pwr_con=%#x st=%#x/%#x", pc, st, st2);
	return ((st & st2) & AUDIO_PWR_STA_MASK) != 0;
}

static void
clocks_enable(vm_offset_t top, vm_offset_t apl, vm_offset_t infra, vm_offset_t afe)
{
	uint32_t v;

	/* Un-gate infra audio bus + 26M BCLK (CLR regs enable clocks on MT6785) */
	wr(infra, INFRA1_CG_CLR, 1u << 25);
	wr(infra, INFRA2_CG_CLR, 1u << 4);

	/* Enable APLL2 (196.608 MHz for 48 kHz family) if not already on */
	redwood_keep("mtkafe: APLL2 pre con0=%#x con1=%#x con2=%#x pwr=%#x",
	    rd(apl, APLL2_CON0), rd(apl, APLL2_CON1), rd(apl, APLL2_CON2), rd(apl, APLL2_PWR_CON0));
	if ((rd(apl, APLL2_CON0) & 1u) == 0) {
		wr(apl, APLL2_PWR_CON0, rd(apl, APLL2_PWR_CON0) | 1u);
		spin_us(5);
		wr(apl, APLL2_PWR_CON0, rd(apl, APLL2_PWR_CON0) & ~2u);
		spin_us(5);
		wr(apl, APLL2_CON2, 0x078fd526u);
		wr(apl, APLL2_CON1, 0x00000000u);
		wr(apl, APLL2_CON0, rd(apl, APLL2_CON0) | 1u);
		spin_us(30);
	}

	/* Top muxes: audio_sel=clk26m(0), aud_intbus_sel=syspll1_d4(1), aud_eng2=apll2_d8(3), aud_2=apll2_ck(1) */
	wr(top, CK_CFG_6_CLR, (3u << 8) | (3u << 16));
	wr(top, CK_CFG_6_SET, (0u << 8) | (1u << 16));
	wr(top, CK_CFG_UPDATE0, (1u << 25) | (1u << 26));

	wr(top, CK_CFG_10_CLR, (3u << 16));
	wr(top, CK_CFG_10_SET, (3u << 16));
	wr(top, CK_CFG_UPDATE1, (1u << 11));

	wr(top, CK_CFG_11_CLR, (1u << 16));
	wr(top, CK_CFG_11_SET, (1u << 16));
	wr(top, CK_CFG_UPDATE1, (1u << 15));
	spin_us(20);

	/* AUDIO_TOP_CON0: active-low clock gates (0 = enabled) */
	v = rd(afe, AUDIO_TOP_CON0);
	uint32_t mask = (1u << 2) | (1u << 9) | (1u << 18) | (1u << 24) | (1u << 25) | (1u << 26) | (1u << 27);
	wr(afe, AUDIO_TOP_CON0, v & ~mask);
	wr(afe, AFE_APLL2_TUNER_CFG, 0x00000435u);
	redwood_keep("mtkafe: clk6=%#x clk10=%#x clk11=%#x atop0=%#x->%#x inf=%#x/%#x",
	    rd(top, CK_CFG_6), rd(top, CK_CFG_10), rd(top, CK_CFG_11),
	    v, rd(afe, AUDIO_TOP_CON0), rd(infra, INFRA1_CG_STA), rd(infra, INFRA2_CG_STA));
}

/* ---- Stage 2: MT6359 codec LOL (3rd DAC) + DAC1/2 power-up ---- */
static void
mt6359_speaker_on(void)
{
	uint16_t id = 0, c7 = 0, c13 = 0, zcd1 = 0;

	/* PMIC audio pad mux (MT6359 playback_gpio_set + Android live snapshot) */
	(void)pmic_write(MT6359_GPIO_MODE2_CLR, 0x0ffe);
	(void)pmic_write(MT6359_GPIO_MODE2_SET, 0x0249);
	(void)pmic_write(MT6359_GPIO_MODE2, 0x0249);
	(void)pmic_write(MT6359_GPIO_MODE3_CLR, 0x0006);
	(void)pmic_write(MT6359_GPIO_MODE3_SET, 0x0001);
	(void)pmic_update(MT6359_GPIO_MODE3, 0x0007, 0x0001);
	(void)pmic_write(MT6359_SMT_CON1, 0x3fff);
	(void)pmic_write(MT6359_DRV_CON3, 0x8888);

	(void)pmic_read(MT6359_AUD_TOP_ID, &id);
	(void)pmic_update(MT6359_LDO_VAUD18_CON0, 0x1, 0x1);           /* VAUD18 ON */
	delay_for_interval(1, NSEC_PER_MSEC);
	(void)pmic_update(MT6359_AUDDEC_ANA_CON13, 1u << 4, 0);        /* AUDGLB ON (clear pwrdn) */
	(void)pmic_update(MT6359_DCXO_CW12, 1u << 13, 1u << 13);       /* XO_AUDIO_EN_M */
	(void)pmic_update(MT6359_AUDENC_ANA_CON23, 1u << 0, 1u << 0);  /* CLKSQ_EN */
	(void)pmic_write(MT6359_AUD_TOP_CKPDN0, 0x2000);               /* match Android live */
	spin_us(300);
	(void)pmic_write(MT6359_AUDIO_TOP_CON0, 0x0000);               /* digital clk un-gate */
	spin_us(300);

	/* 1st/2nd DAC SDM */
	(void)pmic_write(MT6359_AFUNC_AUD_CON2, 0x0006);
	(void)pmic_write(MT6359_AFUNC_AUD_CON0, 0xcba1);
	(void)pmic_write(MT6359_AFUNC_AUD_CON2, 0x0003);
	(void)pmic_write(MT6359_AFUNC_AUD_CON2, 0x000b);
	(void)pmic_write(MT6359_AFUNC_AUD_CON6, 0x0001);

	/* 3rd DAC SDM (Line-Out L -> AW87339 speaker!) */
	(void)pmic_write(MT6359_AFUNC_AUD_CON11, 0x0006);
	(void)pmic_write(MT6359_AFUNC_AUD_CON9, 0xcba1);
	(void)pmic_write(MT6359_AFUNC_AUD_CON11, 0x0003);
	(void)pmic_write(MT6359_AFUNC_AUD_CON11, 0x000b);

	(void)pmic_write(MT6359_AFE_NCP_CFG1, 0x1515);
	(void)pmic_write(MT6359_AFE_NCP_CFG2, 0x0001);
	(void)pmic_write(MT6359_AFE_NCP_CFG0, 0xc800);
	(void)pmic_write(MT6359_AFE_NCP_CFG0, 0xc801);
	(void)pmic_update(MT6359_AFE_UL_DL_CON0, 0xc001, 0x0001);
	(void)pmic_write(MT6359_AFE_DL_SRC2_L, 0x0001);
	(void)pmic_write(MT6359_AFE_TOP_CON0, 0x0000);
	(void)pmic_write(MT6359_ZCD_CON0, 0x0000);

	/* Cap-less LDOs (1.5V) + NV regulator (-1.2V) */
	(void)pmic_write(MT6359_AUDDEC_ANA_CON14, 0x0005);
	(void)pmic_write(MT6359_AUDDEC_ANA_CON14, 0x0015);
	spin_us(200);

	/* mt_lo_event PRE_PMU: LOL driver -> 3rd DAC at 0 dB (index 8) */
	(void)pmic_write(MT6359_AUDDEC_ANA_CON0, 0x3000);
	(void)pmic_write(MT6359_AUDDEC_ANA_CON7, 0x0010);
	(void)pmic_write(MT6359_AUDDEC_ANA_CON11, 0x4880);
	(void)pmic_write(MT6359_AUDDEC_ANA_CON12, 0x0054);
	(void)pmic_write(MT6359_AUDDEC_ANA_CON7, 0x0110);
	(void)pmic_write(MT6359_AUDDEC_ANA_CON7, 0x0112);
	(void)pmic_write(MT6359_AUDDEC_ANA_CON7, 0x0113);
	(void)pmic_write(MT6359_ZCD_CON1, 0x0008);                     /* LOL gain 0 dB */
	(void)pmic_update(MT6359_AUDDEC_ANA_CON13, 1u << 0, 1u << 0);  /* decoder clk ON */
	(void)pmic_write(MT6359_AUDDEC_ANA_CON7, 0x3113);              /* enable 3rd DAC */
	(void)pmic_write(MT6359_AUDDEC_ANA_CON9, 0x0001);              /* low-noise mode */
	(void)pmic_write(MT6359_AUDDEC_ANA_CON7, 0x311b);              /* LOL MUX -> 3rd DAC */

	(void)pmic_read(MT6359_AUDDEC_ANA_CON7, &c7);
	(void)pmic_read(MT6359_AUDDEC_ANA_CON13, &c13);
	(void)pmic_read(MT6359_ZCD_CON1, &zcd1);
	uint16_t gm2 = 0, gm3 = 0, ck0 = 0;
	(void)pmic_read(MT6359_GPIO_MODE2, &gm2);
	(void)pmic_read(MT6359_GPIO_MODE3, &gm3);
	(void)pmic_read(MT6359_AUD_TOP_CKPDN0, &ck0);
	redwood_keep("mtkafe: MT6359 on id=%#x gm2=%#x gm3=%#x ck0=%#x c7=%#x c13=%#x zcd1=%#x",
	    id, gm2, gm3, ck0, c7, c13, zcd1);
}

/* ---- Stage 3: AFE DL2 DMA + ADDA + CH34 setup ---- */
static bool
afe_start_dl2(void)
{
	vm_offset_t va = 0;

	if (kmem_alloc_contig(kernel_map, &va, DMA_BYTES, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		redwood_keep("mtkafe: kmem_alloc_contig(64K) failed");
		return false;
	}
	dma_va = (uint8_t *)va;
	dma_pa = kvtophys(va);
	if (dma_pa == 0) {
		dma_pa = ((uint64_t)pmap_find_phys(kernel_pmap, (addr64_t)va) << PAGE_SHIFT) | (va & PAGE_MASK);
	}
	dcache_clean_range(dma_va, DMA_BYTES);

	/* Audio pins: CLK/SYNC/MOSI0/MOSI1/MOSI2(CH34) -> func 1 */
	gpio_set_mode(PIN_AUD_CLK_MOSI, 1);
	gpio_set_mode(PIN_AUD_SYNC_MOSI, 1);
	gpio_set_mode(PIN_AUD_DAT_MOSI0, 1);
	gpio_set_mode(PIN_AUD_DAT_MOSI1, 1);
	gpio_set_mode(PIN_AUD_MOSI2, 1);

	/* Route DL2_CH1 (7) / DL2_CH2 (8) -> ADDA CH1/2 AND CH3/4 (3rd DAC) */
	wr(afe_base, AFE_CONN3, rd(afe_base, AFE_CONN3) | (1u << 7));
	wr(afe_base, AFE_CONN4, rd(afe_base, AFE_CONN4) | (1u << 8));
	wr(afe_base, AFE_CONN52, rd(afe_base, AFE_CONN52) | (1u << 7));
	wr(afe_base, AFE_CONN53, rd(afe_base, AFE_CONN53) | (1u << 8));

	/* Configure DL2 memory interface: 48 kHz, 16-bit stereo (matches Android 0xa010001 minus HD bit) */
	uint64_t end_pa = dma_pa + DMA_BYTES - 1u;
	wr(afe_base, AFE_DL2_BASE_MSB, (uint32_t)(dma_pa >> 32));
	wr(afe_base, AFE_DL2_BASE, (uint32_t)(dma_pa & 0xffffffffu));
	wr(afe_base, AFE_DL2_END_MSB, (uint32_t)(end_pa >> 32));
	wr(afe_base, AFE_DL2_END, (uint32_t)(end_pa & 0xffffffffu));
	wr(afe_base, AFE_DL2_CON0, (AFE_DL2_RATE_48K << 24) | (1u << 16));

	/* ADDA playback (CH1/2 + CH3/4 3rd DAC) @ 48 kHz + SDM gain & auto-reset (match Android!) */
	wr(afe_base, AFE_AUD_PAD_TOP, 0x30u);
	wr(afe_base, AFE_ADDA_PREDIS_CON0, 0);
	wr(afe_base, AFE_ADDA_PREDIS_CON1, 0);
	wr(afe_base, AFE_ADDA_3RD_PREDIS0, 0);
	wr(afe_base, AFE_ADDA_3RD_PREDIS1, 0);

	uint32_t src_con0 = (ADDA_DL_RATE_48K << 28) | (3u << 24) | (1u << 12) | (1u << 11) | (1u << 1) | 1u;
	wr(afe_base, AFE_ADDA_DL_SRC2_CON1, ADDA_DL_GAIN_NORMAL << 16);
	wr(afe_base, AFE_ADDA_DL_SRC2_CON0, src_con0);
	wr(afe_base, AFE_ADDA_DL_SDM_DC, 0x0700701du);
	wr(afe_base, AFE_ADDA_DL_SDM_RST, 0x80000400u);

	wr(afe_base, AFE_ADDA_3RD_DL_CON1, ADDA_DL_GAIN_NORMAL << 16);
	wr(afe_base, AFE_ADDA_3RD_DL_CON0, src_con0);
	wr(afe_base, AFE_ADDA_3RD_SDM_DC, 0x0700701du);
	wr(afe_base, AFE_ADDA_3RD_SDM_TEST, 0x00007010u);
	wr(afe_base, AFE_ADDA_3RD_SDM_DITH, 0x0000001fu);
	wr(afe_base, AFE_ADDA_3RD_SDM_RST, 0x80000400u);

	wr(afe_base, AFE_ADDA_UL_DL_CON0, 0x60006001u);

	/* Start AFE + DL2 */
	wr(afe_base, AFE_DAC_CON0, rd(afe_base, AFE_DAC_CON0) | (1u << 5) | 1u);
	afe_running = true;
	write_pos = 4096u;
	redwood_keep("mtkafe: DL2 started pa=%#llx dac0=%#x dl2con0=%#x",
	    dma_pa, rd(afe_base, AFE_DAC_CON0), rd(afe_base, AFE_DL2_CON0));
	return true;
}

static uint32_t
dl2_cur_off(void)
{
	uint32_t base_lo = (uint32_t)(dma_pa & 0xffffffffu);
	uint32_t cur = rd(afe_base, AFE_DL2_CUR);

	if (cur < base_lo || cur >= base_lo + DMA_BYTES) {
		return 0;
	}
	return (cur - base_lo) & ~3u;
}

static void
ring_write_pcm(const int16_t *frames, uint32_t count)
{
	uint32_t cur, bytes, ahead;

	if (!afe_running || dma_va == NULL || count == 0) {
		return;
	}
	cur = dl2_cur_off();
	ahead = (write_pos - cur) & (DMA_BYTES - 1u);
	if (ahead < 1024u || ahead > DMA_BYTES - 4096u) {
		write_pos = (cur + 4096u) & (DMA_BYTES - 1u);
	}
	bytes = count * REDWOOD_AUDIO_FRAME;
	if (bytes > DMA_BYTES / 2u) {
		bytes = DMA_BYTES / 2u;
	}
	uint32_t first = DMA_BYTES - write_pos;
	if (first > bytes) {
		first = bytes;
	}
	memcpy(dma_va + write_pos, frames, first);
	dcache_clean_range(dma_va + write_pos, first);
	if (bytes > first) {
		memcpy(dma_va, (const uint8_t *)frames + first, bytes - first);
		dcache_clean_range(dma_va, bytes - first);
	}
	write_pos = (write_pos + bytes) & (DMA_BYTES - 1u);
}

static uint32_t
mtkafe_sink(const int16_t *frames, uint32_t count)
{
	int16_t scaled[256 * 2];

	if (!afe_running) {
		return 0;
	}
	/*
	 * Do NOT call redwood_audio_volume() here: redwood_audio.c holds audio_lock
	 * when invoking the sink callback, so calling back would recurse on audio_lock.
	 * feeder_loop() refreshes vol_below / vol_muted every 15 ms outside audio_lock.
	 */
	lck_mtx_lock(&afe_lock);
	sink_writes++;
	sink_frames += count;
	if (vol_muted) {
		lck_mtx_unlock(&afe_lock);
		return count;
	}
	if (vol_below >= 8u) {
		uint32_t shift = vol_below / 48u;
		if (shift > 6u) {
			shift = 6u;
		}
		uint32_t off = 0;
		while (off < count) {
			uint32_t n = count - off;
			if (n > 256u) {
				n = 256u;
			}
			for (uint32_t i = 0; i < n * 2u; i++) {
				scaled[i] = (int16_t)(frames[off * 2u + i] >> shift);
			}
			ring_write_pcm(scaled, n);
			off += n;
		}
	} else {
		ring_write_pcm(frames, count);
	}
	lck_mtx_unlock(&afe_lock);
	return count;
}

/* Integer-only 3-note ascending melody (C5 -> E5 -> G5 @ 48 kHz) via AP DL2 DMA */
static void
play_test_chime(void)
{
	static const uint32_t periods[3] = { 92u, 73u, 61u }; /* ~522 Hz, ~658 Hz, ~787 Hz */
	int16_t buf[480 * 2];
	uint32_t c0 = dl2_cur_off();
	uint32_t mid_lch = 0, mid_sdm = 0;

	for (uint32_t note = 0; note < 3; note++) {
		uint32_t per = periods[note];
		uint32_t half = per / 2u;
		for (uint32_t blk = 0; blk < 28; blk++) {   /* 28 * 10 ms = 280 ms per note */
			int32_t amp = (blk < 20) ? 9000 : (int32_t)(9000 * (28 - blk) / 8);
			for (uint32_t i = 0; i < 480; i++) {
				uint32_t p = (blk * 480u + i) % per;
				int32_t tri = (p < half) ? ((int32_t)p * 200 / (int32_t)half - 100)
				                         : ((int32_t)(per - p) * 200 / (int32_t)(per - half) - 100);
				int16_t s = (int16_t)((tri * amp) / 100);
				buf[i * 2] = s;
				buf[i * 2 + 1] = s;
			}
			lck_mtx_lock(&afe_lock);
			ring_write_pcm(buf, 480);
			lck_mtx_unlock(&afe_lock);
			if (note == 1 && blk == 10) {
				mid_lch = rd(afe_base, AFE_ADDA_3RD_LCH_MON);
				mid_sdm = rd(afe_base, AFE_ADDA_3RD_SDM_MON);
			}
			delay_for_interval(9, NSEC_PER_MSEC);
		}
		/* 60 ms silence gap between notes */
		memset(buf, 0, sizeof(buf));
		for (uint32_t g = 0; g < 6; g++) {
			lck_mtx_lock(&afe_lock);
			ring_write_pcm(buf, 480);
			lck_mtx_unlock(&afe_lock);
			delay_for_interval(9, NSEC_PER_MSEC);
		}
	}
	uint32_t c1 = dl2_cur_off();
	redwood_keep("mtkafe: melody C5-E5-G5 done cur %#x->%#x mid_lch=%#x mid_sdm=%#x",
	    c0, c1, mid_lch, mid_sdm);
}

static void
feeder_loop(void)
{
	uint32_t last_cur = dl2_cur_off();
	uint32_t beat = 0;

	while (!stop_feeder && afe_running) {
		delay_for_interval(15, NSEC_PER_MSEC);
		uint32_t below = 0, gen = 0;
		bool muted = false;
		if (redwood_audio_volume(&below, &muted, &gen) && gen != last_vol_gen) {
			last_vol_gen = gen;
			vol_below = below;
			vol_muted = muted;
		}
		uint32_t cur = dl2_cur_off();
		uint32_t played = (cur - last_cur) & (DMA_BYTES - 1u);
		if (played > 0 && played < DMA_BYTES / 2u) {
			uint32_t first = DMA_BYTES - last_cur;
			if (first > played) {
				first = played;
			}
			memset(dma_va + last_cur, 0, first);
			dcache_clean_range(dma_va + last_cur, first);
			if (played > first) {
				memset(dma_va, 0, played - first);
				dcache_clean_range(dma_va, played - first);
			}
			last_cur = cur;
		}
		if ((++beat % 667u) == 0u) {
			redwood_keep("mtkafe: cur=%#x sw=%u sf=%u mute=%d", cur, sink_writes, sink_frames, vol_muted ? 1 : 0);
		}
	}
}

static void
probe_thread(__unused void *parameter, __unused wait_result_t result)
{
	vm_offset_t top = ml_io_map(TOPCKGEN_PHYS, 0x1000);
	vm_offset_t apl = ml_io_map(APMIXED_PHYS, 0x1000);
	vm_offset_t infra = ml_io_map(INFRACFG_AO_PHYS, 0x1000);
	vm_offset_t spm = ml_io_map(SPM_PHYS, 0x1000);

	pwrap = (volatile uint32_t *)ml_io_map(PWRAP_PHYS, 0x1000);
	gpio_base = ml_io_map(GPIO_PHYS, 0x1000);
	afe_base = ml_io_map(AFE_PHYS, 0x1000);

	delay_for_interval(4000, NSEC_PER_MSEC);
	redwood_keep("mtkafe: MT6785 level=%u spm=%#x/%#x apw=%#x",
	    level, rd(spm, SPM_PWR_STATUS), rd(spm, SPM_PWR_STATUS_2ND), rd(spm, SPM_AUDIO_PWR_CON));
	say_pmic("AUD_TOP_ID", MT6359_AUD_TOP_ID);
	say_pmic("VAUD18", MT6359_LDO_VAUD18_CON0);
	say_pmic("AUDDEC_CON7", MT6359_AUDDEC_ANA_CON7);
	say_pmic("AUDDEC_CON13", MT6359_AUDDEC_ANA_CON13);

	if (level == 1) {
		redwood_keep("mtkafe: probe done (read-only)");
		thread_terminate(current_thread());
	}
	if (level == 2) {
		aw87339_probe_or_enable(false);
		redwood_keep("mtkafe: probe done (aw87339 id)");
		thread_terminate(current_thread());
	}

	if (!spm_audio_power_on(spm, infra)) {
		redwood_keep("mtkafe: SPM AUDIO failed to power on");
		thread_terminate(current_thread());
	}
	clocks_enable(top, apl, infra, afe_base);
	mt6359_speaker_on();
	if (!afe_start_dl2()) {
		thread_terminate(current_thread());
	}
	aw87339_probe_or_enable(true);

	/* Keep MT6359 SGEN OFF so melody strictly proves AP DL2 DMA -> MT6359 -> AW87339 -> Speaker */
	(void)pmic_write(MT6359_AFE_SGEN_CFG0, 0x0040);
	play_test_chime();
	redwood_keep("mtkafe: conn52=%#x conn53=%#x dl2=%#x dac0=%#x ul_dl=%#x",
	    rd(afe_base, AFE_CONN52), rd(afe_base, AFE_CONN53),
	    rd(afe_base, AFE_DL2_CON0), rd(afe_base, AFE_DAC_CON0),
	    rd(afe_base, AFE_ADDA_UL_DL_CON0));

	if (level >= 4) {
		redwood_audio_set_sink("mt6785-afe", mtkafe_sink);
		feeder_loop();
	}
	thread_terminate(current_thread());
}

void
redwood_mtkafe_init(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("mtkafe", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (kernel_thread_start(probe_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

void
redwood_mtkafe_quiesce(void)
{
	stop_feeder = true;
	if (amp_enabled && gpio_base != 0) {
		aw87339_hw_off();
		amp_enabled = false;
	}
	if (afe_running && afe_base != 0) {
		wr(afe_base, AFE_ADDA_DL_SRC2_CON0, 0);
		wr(afe_base, AFE_ADDA_3RD_DL_CON0, 0);
		wr(afe_base, AFE_ADDA_UL_DL_CON0, 0);
		wr(afe_base, AFE_DAC_CON0, rd(afe_base, AFE_DAC_CON0) & ~((1u << 5) | 1u));
		afe_running = false;
	}
}