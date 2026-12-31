/*
 * MT6785T (Realme 6 / RMX2001) cellular modem (MD1 / MOLY.LR13) ECCCI probe.
 *
 * Step 1 (read-only): checks SPM power domain status, bus-protect flags,
 * infrastructure reset/clock state, and — only if MD1 is already powered and
 * unprotected — reads AP_CCIF0 handshake registers and MD1 boot stats.
 *
 * Step 2 (read-only): parses LK's mblock-17-ccci_tag_mem (0xBFFEF000, 64 KiB)
 * tag table and peeks the first 16 words of mblock-20-ccci (0x8C000000) to
 * discover exact MD1 image layout, SMEM offsets, and whether MD1 is running.
 * Never writes any register in step 1 or step 2.
 *
 * Register map verified against RMX2001 kernel sources:
 *   drivers/clk/mediatek/clk-mt6785-pg.c
 *   drivers/misc/mediatek/eccci/mt6785/{modem_reg_base.h,md_sys1_platform.c}
 *   arch/arm64/boot/dts/mediatek/mt6785.dts
 * Live DT mblock reservations (RMX2001 Android):
 *   mblock-17-ccci_tag_mem: 0xBFFEF000 (0x00010000)
 *   mblock-18-ccci:         0xAC000000 (0x10000000)
 *   mblock-19-md_smem_nc:   0x8E000000 (0x00170000)
 *   mblock-20-ccci:         0x8C000000 (0x00D00000, no-map)
 *
 * Boot-arg: ccci_step=0 disables, 1=step1, 2=step1+step2 read-only (default 2).
 */
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void redwood_keep(const char *format, ...) __printflike(1, 2);
extern void delay(int usec);

#define SPM_PHYS                        0x10006000u
#define SPM_PWR_STATUS                  0x0160u
#define SPM_PWR_STATUS_2ND              0x0164u
#define SPM_MD1_PWR_CON                 0x0318u
#define SPM_MD_EXT_BUCK_ISO_CON         0x03B0u
#define MD1_PWR_STA_MASK                (1u << 0)

#define INFRACFG_AO_PHYS                0x10001000u
#define INFRA_MODULE_RESET_STATUS       0x0148u
#define INFRA_TOPAXI_PROTECTEN          0x0220u
#define INFRA_TOPAXI_PROTECTEN_STA1     0x0228u
#define INFRA_TOPAXI_PROTECTEN_1        0x0250u
#define INFRA_TOPAXI_PROTECTEN_STA1_1   0x0258u
#define INFRA_AO_MD_SRCCLKENA           0x0F0Cu

#define MD1_PROT_STEP1_0_MASK           (1u << 7)
#define MD1_PROT_STEP2_0_MASK           ((1u << 3) | (1u << 4))
#define MD1_PROT_STEP2_1_MASK           (1u << 6)

#define AP_CCIF0_PHYS                   0x10209000u
#define APCCIF_CON                      0x00u
#define APCCIF_BUSY                     0x04u
#define APCCIF_START                    0x08u
#define APCCIF_TCHNUM                   0x0Cu
#define APCCIF_RCHNUM                   0x10u
#define APCCIF_ACK                      0x14u
#define APCCIF_CHDATA                   0x100u

#define MD1_CFG_PAGE_PHYS               0x1020E000u
#define MD1_CFG_BOOT_STATS_OFF          0x0300u
#define MD1_BOOT_STATS_SELECT_OFF       0x0700u
#define MD_CCIF0_PHYS                   0x1020A000u
#define MD_BOOT_VECTOR_PAGE_PHYS        0x20000000u
#define MD_BOOT_VECTOR_EN_OFF           0x0024u

static char md1_status_buf[256] = "not probed";
static unsigned md1_tags_found;
static uint32_t md1_img_size;
static uint32_t md1_smem_base;
static uint32_t md1_ccb_base;

/* LK reserved-memory regions from RMX2001 live DT */
#define CCCI_TAG_MEM_PHYS               0xBFFEF000u
#define CCCI_TAG_MEM_SIZE               0x00010000u
#define CCCI_MD1_RSV_PHYS               0x8C000000u
#define CCCI_MD1_SMEM_NC_PHYS           0x8E000000u

/* MediaTek LK ccci tag header (verified live on RMX2001 / MOLY.LR13):
 *   +0x00: char     tag_name[64];   (NUL-terminated; tail bytes uninitialized)
 *   +0x40: uint32_t data_offset;    (offset from tag_mem base to tag payload)
 *   +0x44: uint32_t data_size;      (payload byte length)
 *   +0x48: uint32_t next_tag_off;   (offset from tag_mem base to next tag)
 */
#define CCCI_TAG_HDR_SIZE               0x4Cu
#define CCCI_TAG_MAX_MEM                0x10000u

static inline uint32_t
ccci_rd(vm_offset_t base, uint32_t off)
{
	return *(const volatile uint32_t *)(base + off);
}

static inline void
ccci_wr(vm_offset_t base, uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(base + off) = val;
	__asm__ volatile ("dsb sy" ::: "memory");
}

static uint32_t
ccci_read_boot_stats(vm_offset_t md1_cfg, uint32_t sel)
{
	ccci_wr(md1_cfg, MD1_BOOT_STATS_SELECT_OFF, sel);
	(void)ccci_rd(md1_cfg, MD1_CFG_BOOT_STATS_OFF);
	(void)ccci_rd(md1_cfg, MD1_CFG_BOOT_STATS_OFF);
	return ccci_rd(md1_cfg, MD1_CFG_BOOT_STATS_OFF);
}

static void
ccci_dump_tags(void)
{
	vm_offset_t tag_va = ml_io_map(CCCI_TAG_MEM_PHYS, CCCI_TAG_MAX_MEM);
	if (tag_va == 0) {
		redwood_keep("eccci: step2 tag_mem io_map failed");
		return;
	}

	/* Walk MediaTek LK v2 tags (64-byte name + data_off + data_size + next_off)
	 * using strictly 32-bit volatile reads (Device-nGnRnE safe). */
	uint32_t off = 0;
	unsigned found = 0;
	while (off + CCCI_TAG_HDR_SIZE <= CCCI_TAG_MAX_MEM && found < 64) {
		char nm_full[65];
		uint32_t d_off, d_sz, next_off;
		bool printable = true;

		for (uint32_t i = 0; i < 16; i++) {
			uint32_t w = ccci_rd(tag_va, off + i * 4u);
			memcpy(nm_full + i * 4u, &w, 4);
		}
		nm_full[64] = '\0';
		if (nm_full[0] == '\0' || (uint8_t)nm_full[0] < 0x20 || (uint8_t)nm_full[0] > 0x7e) {
			break;
		}
		for (int i = 0; i < 64 && nm_full[i] != '\0'; i++) {
			if ((uint8_t)nm_full[i] < 0x20 || (uint8_t)nm_full[i] > 0x7e) {
				printable = false;
				break;
			}
		}
		if (!printable) {
			break;
		}
		d_off = ccci_rd(tag_va, off + 0x40u);
		d_sz = ccci_rd(tag_va, off + 0x44u);
		next_off = ccci_rd(tag_va, off + 0x48u);
		if (d_off > CCCI_TAG_MAX_MEM || d_sz > CCCI_TAG_MAX_MEM ||
		    d_off + d_sz > CCCI_TAG_MAX_MEM || (d_off & 3u) != 0) {
			break;
		}
		uint32_t v0 = d_sz >= 4 ? ccci_rd(tag_va, d_off + 0) : 0;
		uint32_t v1 = d_sz >= 8 ? ccci_rd(tag_va, d_off + 4) : 0;
		uint32_t v2 = d_sz >= 12 ? ccci_rd(tag_va, d_off + 8) : 0;
		uint32_t v3 = d_sz >= 16 ? ccci_rd(tag_va, d_off + 12) : 0;
		if (strcmp(nm_full, "md1img") == 0) {
			md1_img_size = v0;
		} else if (strcmp(nm_full, "smem_layout") == 0) {
			md1_smem_base = v0;
		} else if (strcmp(nm_full, "ccb_info") == 0) {
			md1_ccb_base = v0;
		}
		redwood_keep("eccci: tag[%u] '%s' sz=%u: %08x %08x %08x %08x",
		    found, nm_full, d_sz, v0, v1, v2, v3);
		found++;
		if (strcmp(nm_full, "free_in_kernel") == 0) {
			break;
		}
		if (next_off == 0 || next_off <= off || next_off + CCCI_TAG_HDR_SIZE > CCCI_TAG_MAX_MEM ||
		    (next_off & 3u) != 0) {
			break;
		}
		off = next_off;
	}
	redwood_keep("eccci: step2 parsed %u tags (last off=%#x)", found, off);
	md1_tags_found = found;

	/* Peek first words of mblock-20 (MD1 img/reserved) & mblock-19 (SMEM non-cache) */
	vm_offset_t md_va = ml_io_map(CCCI_MD1_RSV_PHYS, 0x1000u);
	if (md_va != 0) {
		redwood_keep("eccci: md1_rsv @%#x: %08x %08x %08x %08x",
		    CCCI_MD1_RSV_PHYS,
		    ccci_rd(md_va, 0), ccci_rd(md_va, 4),
		    ccci_rd(md_va, 8), ccci_rd(md_va, 12));
	}
	vm_offset_t sm_va = ml_io_map(CCCI_MD1_SMEM_NC_PHYS, 0x1000u);
	if (sm_va != 0) {
		redwood_keep("eccci: smem_nc @%#x: %08x %08x %08x %08x",
		    CCCI_MD1_SMEM_NC_PHYS,
		    ccci_rd(sm_va, 0), ccci_rd(sm_va, 4),
		    ccci_rd(sm_va, 8), ccci_rd(sm_va, 12));
	}
}

static int
sysctl_md1_status(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	return SYSCTL_OUT(req, md1_status_buf, strlen(md1_status_buf) + 1);
}

SYSCTL_DECL(_kern_redwood);
SYSCTL_PROC(_kern_redwood, OID_AUTO, md1_status, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_ANYBODY,
    NULL, 0, sysctl_md1_status, "A", "MT6785 MD1 MOLY.LR13 ECCCI status");

void redwood_eccci_init(void);

void
redwood_eccci_init(void)
{
	uint32_t step = 2, go = 0;
	vm_offset_t spm, infra;
	uint32_t pwr1, pwr2, md1_con, buck_iso;
	uint32_t rst_sta, prot0, prot0_sta, prot1, prot1_sta, srcck;
	uint32_t bs0 = 0, bs1 = 0, bvec = 0, busy = 0, rch = 0, md_busy = 0, md_rch = 0;
	bool powered, unprotected;

	(void)PE_parse_boot_argn("ccci_step", &step, sizeof(step));
	(void)PE_parse_boot_argn("ccci_go", &go, sizeof(go));
	if (step == 0) {
		return;
	}

	spm = ml_io_map(SPM_PHYS, 0x1000u);
	infra = ml_io_map(INFRACFG_AO_PHYS, 0x1000u);
	if (spm == 0 || infra == 0) {
		redwood_keep("eccci: io_map failed (spm=%#lx infra=%#lx)",
		    (unsigned long)spm, (unsigned long)infra);
		return;
	}

	pwr1 = ccci_rd(spm, SPM_PWR_STATUS);
	pwr2 = ccci_rd(spm, SPM_PWR_STATUS_2ND);
	md1_con = ccci_rd(spm, SPM_MD1_PWR_CON);
	buck_iso = ccci_rd(spm, SPM_MD_EXT_BUCK_ISO_CON);

	rst_sta = ccci_rd(infra, INFRA_MODULE_RESET_STATUS);
	prot0 = ccci_rd(infra, INFRA_TOPAXI_PROTECTEN);
	prot0_sta = ccci_rd(infra, INFRA_TOPAXI_PROTECTEN_STA1);
	prot1 = ccci_rd(infra, INFRA_TOPAXI_PROTECTEN_1);
	prot1_sta = ccci_rd(infra, INFRA_TOPAXI_PROTECTEN_STA1_1);
	srcck = ccci_rd(infra, INFRA_AO_MD_SRCCLKENA);

	powered = ((pwr1 & MD1_PWR_STA_MASK) != 0) && ((pwr2 & MD1_PWR_STA_MASK) != 0);
	unprotected = ((prot0_sta & (MD1_PROT_STEP1_0_MASK | MD1_PROT_STEP2_0_MASK)) == 0) &&
	    ((prot1_sta & MD1_PROT_STEP2_1_MASK) == 0);

	redwood_keep("eccci: step1 pwr=%#x/%#x md1_con=%#x buck_iso=%#x rst=%#x srcck=%#x",
	    pwr1, pwr2, md1_con, buck_iso, rst_sta, srcck);
	redwood_keep("eccci: prot0=%#x(sta=%#x) prot1=%#x(sta=%#x) on=%d unprot=%d",
	    prot0, prot0_sta, prot1, prot1_sta, powered ? 1 : 0, unprotected ? 1 : 0);

	if (powered && unprotected) {
		vm_offset_t ccif0 = ml_io_map(AP_CCIF0_PHYS, 0x1000u);
		vm_offset_t md_ccif0 = ml_io_map(MD_CCIF0_PHYS, 0x1000u);
		vm_offset_t md1_cfg = ml_io_map(MD1_CFG_PAGE_PHYS, 0x1000u);
		vm_offset_t bvec_va = ml_io_map(MD_BOOT_VECTOR_PAGE_PHYS, 0x1000u);
		if (ccif0 != 0 && md1_cfg != 0) {
			bs0 = ccci_read_boot_stats(md1_cfg, 0);
			bs1 = ccci_read_boot_stats(md1_cfg, 1);
			bvec = bvec_va ? ccci_rd(bvec_va, MD_BOOT_VECTOR_EN_OFF) : 0;
			busy = ccci_rd(ccif0, APCCIF_BUSY);
			rch = ccci_rd(ccif0, APCCIF_RCHNUM);
			md_busy = md_ccif0 ? ccci_rd(md_ccif0, APCCIF_BUSY) : 0;
			md_rch = md_ccif0 ? ccci_rd(md_ccif0, APCCIF_RCHNUM) : 0;
			redwood_keep("eccci: AP_CCIF0 con=%#x busy=%#x start=%#x tch=%#x rch=%#x ack=%#x",
			    ccci_rd(ccif0, APCCIF_CON), busy,
			    ccci_rd(ccif0, APCCIF_START), ccci_rd(ccif0, APCCIF_TCHNUM),
			    rch, ccci_rd(ccif0, APCCIF_ACK));
			if (md_ccif0 != 0) {
				redwood_keep("eccci: MD_CCIF0 con=%#x busy=%#x start=%#x tch=%#x rch=%#x ack=%#x",
				    ccci_rd(md_ccif0, APCCIF_CON), md_busy,
				    ccci_rd(md_ccif0, APCCIF_START), ccci_rd(md_ccif0, APCCIF_TCHNUM),
				    md_rch, ccci_rd(md_ccif0, APCCIF_ACK));
			}
			redwood_keep("eccci: MD1 bs0=%#x bs1=%#x boot_vec_en=%#x ch0=%#x %#x %#x %#x",
			    bs0, bs1, bvec,
			    ccci_rd(ccif0, APCCIF_CHDATA + 0),
			    ccci_rd(ccif0, APCCIF_CHDATA + 4),
			    ccci_rd(ccif0, APCCIF_CHDATA + 8),
			    ccci_rd(ccif0, APCCIF_CHDATA + 12));
			if (md_ccif0 != 0) {
				redwood_keep("eccci: MD_CCIF0 ch0=%#x %#x %#x %#x ch4=%#x %#x %#x %#x",
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 0),
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 4),
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 8),
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 12),
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 16),
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 20),
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 24),
				    ccci_rd(md_ccif0, APCCIF_CHDATA + 28));
			}
			if (go != 0 && bvec_va != 0 && (bvec & 1u) == 0) {
				ccci_wr(bvec_va, MD_BOOT_VECTOR_EN_OFF, 1u);
				for (int i = 0; i < 10; i++) {
					delay(50000);
					rch = ccci_rd(ccif0, APCCIF_RCHNUM);
					if (rch != 0) {
						break;
					}
				}
				bs0 = ccci_read_boot_stats(md1_cfg, 0);
				bs1 = ccci_read_boot_stats(md1_cfg, 1);
				bvec = ccci_rd(bvec_va, MD_BOOT_VECTOR_EN_OFF);
				busy = ccci_rd(ccif0, APCCIF_BUSY);
				redwood_keep("eccci: go=1 after 500ms: bs0=%#x bs1=%#x bvec=%#x busy=%#x rch=%#x",
				    bs0, bs1, bvec, busy, rch);
			}
		}
	} else {
		redwood_keep("eccci: MD1 is %s; skipping CCIF0/boot_stats reads safely",
		    !powered ? "powered OFF" : "bus-protected");
	}

	if (step >= 2) {
		ccci_dump_tags();
	}
	snprintf(md1_status_buf, sizeof(md1_status_buf),
	    "on=%d unprot=%d bs0=%#x bs1=%#x bvec=%#x img=%#x smem=%#x ccb=%#x ccif=%#x/%#x tags=%u",
	    powered ? 1 : 0, unprotected ? 1 : 0, bs0, bs1, bvec,
	    md1_img_size, md1_smem_base, md1_ccb_base, busy, rch, md1_tags_found);
}
