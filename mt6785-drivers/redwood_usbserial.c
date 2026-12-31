/*
 * Live USB 2.0 CDC-ACM Serial Console for Realme 6 (RMX2001 / MT6785T SSUSB / MTU3).
 *
 * Adopts DualCore's already-enumerated COM/ttyACM session without disconnecting when
 * possible, otherwise brings up U2PHY + INFRACFG_AO_USB_CG + SSUSB in polled PIO mode.
 * Streams osfmk/arm64/loader_return.c's lock-free usb_tap_buf[] live over EP1 IN!
 *
 * Proven hardware quirks (verified live on RMX2001 COM12 / VID_1209:PID_DC01):
 *   - U2PHY COM_BASE = 0x11e40300, INFRACFG_AO_USB_CG = 0x100010a8 bit 1
 *   - SET_ADDRESS writes U3D_DEVICE_CONF DEV_ADDR BEFORE EP0_SETUPPKTRDY | EP0_DATAEND
 *   - MTU3D EP0 IN requires TXPKTRDY first, wait clear, then DATAEND separately
 *   - MU3D FIFO byte count depends on store width (32/16/8-bit writes)
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

#define USB_TAP_SIZE        65536u
extern char usb_tap_buf[USB_TAP_SIZE];
extern uint32_t usb_tap_head;

#define U3_PHYS             0x11200000ULL
#define U2PHY_PHYS          0x11e40000ULL
#define INFRACFG_PHYS       0x10001000ULL

#define U3_DEV_OFF          0x1000u
#define U3_EPCTL_OFF        0x1800u
#define U3_USB2_OFF         0x3400u
#define U3_IPPC_OFF         0x3e00u

#define U3_EP0CSR           (U3_DEV_OFF + 0x100u)
#define U3_RXCOUNT0         (U3_DEV_OFF + 0x108u)
#define U3_TXCSR0(ep)       (U3_DEV_OFF + 0x100u + (uint32_t)(ep) * 0x10u)
#define U3_TXCSR1(ep)       (U3_DEV_OFF + 0x104u + (uint32_t)(ep) * 0x10u)
#define U3_TXCSR2(ep)       (U3_DEV_OFF + 0x108u + (uint32_t)(ep) * 0x10u)
#define U3_RXCSR0(ep)       (U3_DEV_OFF + 0x200u + (uint32_t)(ep) * 0x10u)
#define U3_RXCSR1(ep)       (U3_DEV_OFF + 0x204u + (uint32_t)(ep) * 0x10u)
#define U3_RXCSR2(ep)       (U3_DEV_OFF + 0x208u + (uint32_t)(ep) * 0x10u)
#define U3_RXCSR3(ep)       (U3_DEV_OFF + 0x20cu + (uint32_t)(ep) * 0x10u)
#define U3_FIFO(ep)         (U3_DEV_OFF + 0x300u + (uint32_t)(ep) * 0x10u)
#define U3_MISC_CTRL        (U3_DEV_OFF + 0xc84u)
#define U3_EPISR            (U3_DEV_OFF + 0x080u)

#define U3_DEVICE_CONF      (U3_EPCTL_OFF + 0x00u)
#define U3_EP_RST           (U3_EPCTL_OFF + 0x04u)

#define U3_POWER_MGMT       (U3_USB2_OFF + 0x04u)
#define U3_COMMON_INTR_EN   (U3_USB2_OFF + 0x18u)
#define U3_COMMON_INTR      (U3_USB2_OFF + 0x1cu)

#define U3_IP_PW_CTRL0      (U3_IPPC_OFF + 0x00u)
#define U3_IP_PW_CTRL2      (U3_IPPC_OFF + 0x08u)
#define U3_IP_PW_STS1       (U3_IPPC_OFF + 0x10u)
#define U3_U3_CTRL_0P       (U3_IPPC_OFF + 0x30u)
#define U3_U2_CTRL_0P       (U3_IPPC_OFF + 0x50u)
#define U3_REF_CK_CTRL      (U3_IPPC_OFF + 0x8cu)

#define U2PHY_ACR6          0x318u
#define U2PHY_ACR4          0x320u
#define U2PHY_DTM0          0x368u
#define U2PHY_DTM1          0x36cu

#define U3_EP0_RXPKTRDY     (1u << 16)
#define U3_EP0_SETUPPKTRDY  (1u << 17)
#define U3_EP0_TXPKTRDY     (1u << 18)
#define U3_EP0_DATAEND      (1u << 19)
#define U3_EP0_DPHTX        (1u << 20)
#define U3_EP0_SENTSTALL    (1u << 22)
#define U3_EP0_SENDSTALL    (1u << 25)
#define U3_EP0_W1C_MASK     (U3_EP0_RXPKTRDY | U3_EP0_SETUPPKTRDY | U3_EP0_SENTSTALL)

#define U3_TX_TXPKTRDY      (1u << 16)
#define U3_TX_SENTSTALL     (1u << 22)
#define U3_TX_FIFOEMPTY     (1u << 24)
#define U3_RX_RXPKTRDY      (1u << 16)
#define U3_RX_SENTSTALL     (1u << 22)

#define U3_PM_SUSPENDM_EN   (1u << 0)
#define U3_PM_HS_ENABLE     (1u << 5)
#define U3_PM_SOFT_CONN     (1u << 6)
#define U3_INTR_RESET       (1u << 2)
#define U3_INTR_DISCONN     (1u << 5)

static vm_offset_t u3, u2phy, infra;
static int configured, dtr_open, is_hs;
static uint8_t line_coding[7] = { 0x00, 0xc2, 0x01, 0x00, 0x00, 0x00, 0x08 };
static const uint8_t *ep0_buf;
static uint32_t ep0_len;
static int ep0_need_dataend, ep0_in_active;

extern bool RedwoodFramebufferGrab565(uint16_t *out, uint32_t out_w, uint32_t out_h);

#define SNAP_W 540u
#define SNAP_H 1200u
static volatile int g_snap_req;
static uint16_t g_snap_px[SNAP_W * SNAP_H];

void
redwood_usbserial_snap_request(void)
{
	__atomic_store_n(&g_snap_req, 1, __ATOMIC_RELEASE);
}

static const uint8_t dev_desc[18] = {
	18, 0x01, 0x00, 0x02, 0x02, 0x02, 0x00, 64,
	0x09, 0x12, 0x01, 0xdc, 0x00, 0x01, 1, 2, 3, 1
};
static uint8_t cfg_desc[67] = {
	9, 0x02, 67, 0, 2, 1, 0, 0x80, 250,
	9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
	5, 0x24, 0x00, 0x10, 0x01,
	5, 0x24, 0x01, 0x00, 1,
	4, 0x24, 0x02, 0x02,
	5, 0x24, 0x06, 0, 1,
	7, 0x05, 0x82, 0x03, 16, 0, 16,
	9, 0x04, 1, 0, 2, 0x0a, 0x00, 0x00, 0,
	7, 0x05, 0x01, 0x02, 0x40, 0x00, 0,
	7, 0x05, 0x81, 0x02, 0x40, 0x00, 0,
};
static const uint8_t str0[4] = { 4, 0x03, 0x09, 0x04 };
static const uint8_t str1[] = { 18, 0x03, 'D',0,'u',0,'a',0,'l',0,'C',0,'o',0,'r',0,'e',0 };
static const uint8_t str2[] = { 30, 0x03, 'R',0,'M',0,'X',0,'2',0,'0',0,'0',0,'1',0,' ',0,'S',0,'e',0,'r',0,'i',0,'a',0,'l',0 };
static const uint8_t str3[] = { 16, 0x03, 'D',0,'C',0,'-',0,'0',0,'0',0,'0',0,'1',0 };
static const uint8_t qual_desc[10] = { 10, 0x06, 0x00, 0x02, 0x02, 0x02, 0x00, 64, 1, 0 };

static inline uint32_t rd(vm_offset_t b, uint32_t o) { return *(volatile uint32_t *)(b + o); }
static inline void wr(vm_offset_t b, uint32_t o, uint32_t v) { *(volatile uint32_t *)(b + o) = v; }

static void
fifo_write(uint32_t ep, const uint8_t *buf, uint32_t len)
{
	vm_offset_t a = u3 + U3_FIFO(ep);
	uint32_t i = 0;

	while (len - i >= 4u) {
		uint32_t w = (uint32_t)buf[i] | ((uint32_t)buf[i + 1u] << 8) |
		    ((uint32_t)buf[i + 2u] << 16) | ((uint32_t)buf[i + 3u] << 24);
		*(volatile uint32_t *)a = w;
		i += 4u;
	}
	if (len - i >= 2u) {
		uint16_t h = (uint16_t)buf[i] | ((uint16_t)buf[i + 1u] << 8);
		*(volatile uint16_t *)a = h;
		i += 2u;
	}
	if (len - i == 1u) {
		*(volatile uint8_t *)a = buf[i];
	}
}

static void
fifo_read(uint32_t ep, uint8_t *buf, uint32_t len)
{
	vm_offset_t a = u3 + U3_FIFO(ep);
	uint32_t i = 0;

	while (i < len) {
		uint32_t w = *(volatile uint32_t *)a;
		for (uint32_t k = 0; k < 4u && i < len; k++, i++) {
			if (buf) {
				buf[i] = (uint8_t)((w >> (k * 8u)) & 0xffu);
			}
		}
	}
}

static inline void
ep0_csr(uint32_t bits)
{
	wr(u3, U3_EP0CSR, (rd(u3, U3_EP0CSR) & ~U3_EP0_W1C_MASK) | bits);
}

static void
ep0_send_next(void)
{
	uint32_t chunk = ep0_len > 64u ? 64u : ep0_len;
	if (chunk) {
		fifo_write(0u, ep0_buf, chunk);
		ep0_buf += chunk;
		ep0_len -= chunk;
	}
	ep0_need_dataend = (ep0_len == 0u) ? 1 : 0;
	ep0_in_active = 1;
	ep0_csr(U3_EP0_TXPKTRDY);
}

static void
config_eps(void)
{
	is_hs = ((rd(u3, U3_DEVICE_CONF) & 7u) == 3u);
	uint32_t maxp = is_hs ? 512u : 64u;
	uint32_t seg = is_hs ? 9u : 6u;

	cfg_desc[57] = (uint8_t)(maxp & 0xffu);
	cfg_desc[58] = (uint8_t)(maxp >> 8);
	cfg_desc[64] = (uint8_t)(maxp & 0xffu);
	cfg_desc[65] = (uint8_t)(maxp >> 8);

	wr(u3, U3_EP_RST, 0x1u | (0x1u << 1) | (0x3u << 17));
	delay(10);
	wr(u3, U3_EP_RST, 0u);
	wr(u3, U3_EP0CSR, 64u);
	wr(u3, U3_TXCSR0(1u), maxp);
	wr(u3, U3_TXCSR1(1u), 0x00u);
	wr(u3, U3_TXCSR2(1u), (seg << 16) | 0u);
	wr(u3, U3_RXCSR0(1u), maxp);
	wr(u3, U3_RXCSR1(1u), 0x00u);
	wr(u3, U3_RXCSR2(1u), (seg << 16) | 0u);
	wr(u3, U3_TXCSR0(2u), 16u);
	wr(u3, U3_TXCSR1(2u), 0x10u);
	wr(u3, U3_TXCSR2(2u), (16u << 24) | (4u << 16) | (512u >> 4));
}

static void
handle_setup(void)
{
	uint8_t req[8];
	uint32_t cnt = rd(u3, U3_RXCOUNT0) & 0x3ffu;

	if (cnt < 8u) {
		fifo_read(0u, req, cnt);
		ep0_csr(U3_EP0_SETUPPKTRDY);
		return;
	}
	fifo_read(0u, req, 8u);
	if (cnt > 8u) {
		fifo_read(0u, NULL, cnt - 8u);
	}

	uint8_t bm = req[0], br = req[1];
	uint16_t wVal = (uint16_t)req[2] | ((uint16_t)req[3] << 8);
	uint16_t wLen = (uint16_t)req[6] | ((uint16_t)req[7] << 8);

	if ((bm & 0x60u) == 0x20u) {
		if (br == 0x20u) {
			wr(u3, U3_EP0CSR, (rd(u3, U3_EP0CSR) & ~(U3_EP0_W1C_MASK | U3_EP0_DPHTX)) | U3_EP0_SETUPPKTRDY);
			for (uint32_t t = 0; t < 20000u; t++) {
				if (rd(u3, U3_EP0CSR) & U3_EP0_RXPKTRDY) {
					uint32_t n = rd(u3, U3_RXCOUNT0) & 0x3ffu;
					if (n > 7u) n = 7u;
					fifo_read(0u, line_coding, n);
					ep0_csr(U3_EP0_RXPKTRDY | U3_EP0_DATAEND);
					return;
				}
				delay(2);
			}
			return;
		} else if (br == 0x21u) {
			wr(u3, U3_EP0CSR, (rd(u3, U3_EP0CSR) & ~U3_EP0_W1C_MASK) | U3_EP0_SETUPPKTRDY | U3_EP0_DPHTX);
			ep0_buf = line_coding;
			ep0_len = wLen < 7u ? wLen : 7u;
			ep0_send_next();
			return;
		} else if (br == 0x22u) {
			dtr_open = (wVal & 1u) ? 1 : 0;
			ep0_csr(U3_EP0_SETUPPKTRDY | U3_EP0_DATAEND);
			return;
		}
		ep0_csr(U3_EP0_SETUPPKTRDY | U3_EP0_DATAEND);
		return;
	}

	switch (br) {
	case 0x05u:
		wr(u3, U3_DEVICE_CONF, (rd(u3, U3_DEVICE_CONF) & ~(0x7fu << 24)) | ((uint32_t)(wVal & 0x7fu) << 24));
		ep0_csr(U3_EP0_SETUPPKTRDY | U3_EP0_DATAEND);
		break;
	case 0x06u: {
		uint8_t dt = (uint8_t)(wVal >> 8), di = (uint8_t)(wVal & 0xffu);
		const uint8_t *p = NULL;
		uint32_t plen = 0;
		if (dt == 1u) { p = dev_desc; plen = sizeof(dev_desc); }
		else if (dt == 2u) { p = cfg_desc; plen = sizeof(cfg_desc); }
		else if (dt == 6u) { p = qual_desc; plen = sizeof(qual_desc); }
		else if (dt == 3u) {
			if (di == 0u) { p = str0; plen = sizeof(str0); }
			else if (di == 1u) { p = str1; plen = sizeof(str1); }
			else if (di == 2u) { p = str2; plen = sizeof(str2); }
			else if (di == 3u) { p = str3; plen = sizeof(str3); }
		}
		if (!p) {
			ep0_csr(U3_EP0_SETUPPKTRDY | U3_EP0_SENDSTALL);
			break;
		}
		if (plen > wLen) plen = wLen;
		wr(u3, U3_EP0CSR, (rd(u3, U3_EP0CSR) & ~U3_EP0_W1C_MASK) | U3_EP0_SETUPPKTRDY | U3_EP0_DPHTX);
		ep0_buf = p;
		ep0_len = plen;
		ep0_send_next();
		break;
	}
	case 0x09u:
		config_eps();
		configured = (wVal & 0xffu) ? 1 : 0;
		ep0_csr(U3_EP0_SETUPPKTRDY | U3_EP0_DATAEND);
		break;
	case 0x08u: {
		static uint8_t cv;
		cv = (uint8_t)configured;
		wr(u3, U3_EP0CSR, (rd(u3, U3_EP0CSR) & ~U3_EP0_W1C_MASK) | U3_EP0_SETUPPKTRDY | U3_EP0_DPHTX);
		ep0_buf = &cv;
		ep0_len = 1u;
		ep0_send_next();
		break;
	}
	case 0x00u: {
		static const uint8_t z2[2] = { 0, 0 };
		wr(u3, U3_EP0CSR, (rd(u3, U3_EP0CSR) & ~U3_EP0_W1C_MASK) | U3_EP0_SETUPPKTRDY | U3_EP0_DPHTX);
		ep0_buf = z2;
		ep0_len = 2u;
		ep0_send_next();
		break;
	}
	default:
		ep0_csr(U3_EP0_SETUPPKTRDY | U3_EP0_SENDSTALL);
		break;
	}
}

static void
ssusb_bring_up(void)
{
	/* If DualCore already enumerated COMx, adopt it seamlessly with zero disconnect! */
	uint32_t addr = (rd(u3, U3_DEVICE_CONF) >> 24) & 0x7fu;
	if (addr != 0u && (rd(u3, U3_POWER_MGMT) & U3_PM_SOFT_CONN)) {
		is_hs = ((rd(u3, U3_DEVICE_CONF) & 7u) == 3u);
		configured = 1;
		dtr_open = 1;
		return;
	}

	wr(infra, 0xa8u, 1u << 1);
	delay(50);
	wr(u2phy, U2PHY_ACR4, rd(u2phy, U2PHY_ACR4) & ~((1u << 9) | (1u << 8)));
	wr(u2phy, U2PHY_DTM0, rd(u2phy, U2PHY_DTM0) & ~((1u << 26) | (1u << 23) | (1u << 21) | (1u << 20) |
	    (1u << 19) | (1u << 18) | (1u << 17) | (0xfu << 10) | (1u << 7) | (1u << 6) | (0x3u << 4) | (1u << 2)));
	wr(u2phy, U2PHY_ACR6, (rd(u2phy, U2PHY_ACR6) & ~(1u << 23)) | (1u << 20));
	delay(800);
	wr(u2phy, U2PHY_DTM1, (rd(u2phy, U2PHY_DTM1) & ~((1u << 16) | (1u << 4))) |
	    (1u << 13) | (1u << 12) | (1u << 11) | (1u << 10) | (1u << 9) |
	    (1u << 5) | (1u << 3) | (1u << 2) | (1u << 1));
	delay(200);

	wr(u3, U3_IP_PW_CTRL0, rd(u3, U3_IP_PW_CTRL0) | 1u);
	delay(50);
	wr(u3, U3_IP_PW_CTRL0, rd(u3, U3_IP_PW_CTRL0) & ~1u);
	wr(u3, U3_IP_PW_CTRL2, rd(u3, U3_IP_PW_CTRL2) & ~1u);
	wr(u3, U3_U3_CTRL_0P, rd(u3, U3_U3_CTRL_0P) | 0x3u);
	wr(u3, U3_U2_CTRL_0P, rd(u3, U3_U2_CTRL_0P) & ~0x7u);
	wr(u3, U3_REF_CK_CTRL, rd(u3, U3_REF_CK_CTRL) | 0x7u);
	for (uint32_t i = 0; i < 500u; i++) {
		if ((rd(u3, U3_IP_PW_STS1) & ((1u << 10) | (1u << 24))) == ((1u << 10) | (1u << 24))) {
			break;
		}
		delay(10);
	}
	wr(u3, U3_MISC_CTRL, 0u);
	wr(u3, U3_DEVICE_CONF, (rd(u3, U3_DEVICE_CONF) & ~((1u << 18) | (1u << 16))) | (1u << 17));
	wr(u3, U3_DEVICE_CONF, rd(u3, U3_DEVICE_CONF) & ~(0x7fu << 24));
	wr(u3, U3_EP0CSR, 64u);
	wr(u3, U3_COMMON_INTR_EN, 0u);
	wr(u3, U3_COMMON_INTR, 0xffffffffu);
	wr(u3, U3_EPISR, 0xffffffffu);
	wr(u3, U3_POWER_MGMT, (rd(u3, U3_POWER_MGMT) & ~U3_PM_SOFT_CONN) | U3_PM_HS_ENABLE);
	delay(20000);
	wr(u3, U3_POWER_MGMT, rd(u3, U3_POWER_MGMT) | U3_PM_HS_ENABLE | U3_PM_SOFT_CONN | U3_PM_SUSPENDM_EN);
}

static void
usb_poll_once(void)
{
	uint32_t cmn = rd(u3, U3_COMMON_INTR);
	if (cmn) {
		wr(u3, U3_COMMON_INTR, cmn);
		if (cmn & U3_INTR_RESET) {
			configured = 0;
			dtr_open = 0;
			ep0_buf = NULL;
			ep0_len = 0;
			ep0_need_dataend = 0;
			ep0_in_active = 0;
			wr(u3, U3_DEVICE_CONF, rd(u3, U3_DEVICE_CONF) & ~(0x7fu << 24));
			config_eps();
		}
		if (cmn & U3_INTR_DISCONN) {
			configured = 0;
			dtr_open = 0;
		}
	}

	uint32_t csr0 = rd(u3, U3_EP0CSR);
	if (csr0 & U3_EP0_SENTSTALL) {
		wr(u3, U3_EP0CSR, (csr0 & ~U3_EP0_W1C_MASK) | U3_EP0_SENTSTALL);
	}
	if (csr0 & U3_EP0_SETUPPKTRDY) {
		ep0_in_active = 0;
		ep0_need_dataend = 0;
		handle_setup();
	} else if (ep0_in_active && !(csr0 & U3_EP0_TXPKTRDY)) {
		if (ep0_len) {
			ep0_send_next();
		} else if (ep0_need_dataend) {
			ep0_need_dataend = 0;
			ep0_in_active = 0;
			ep0_csr(U3_EP0_DATAEND);
		} else {
			ep0_in_active = 0;
		}
	} else if (csr0 & U3_EP0_RXPKTRDY) {
		uint32_t n = rd(u3, U3_RXCOUNT0) & 0x3ffu;
		if (n) fifo_read(0u, NULL, n);
		ep0_csr(U3_EP0_RXPKTRDY);
	}

	if (configured) {
		uint32_t rxcsr = rd(u3, U3_RXCSR0(1u));
		if (rxcsr & U3_RX_RXPKTRDY) {
			uint32_t n = (rd(u3, U3_RXCSR3(1u)) >> 16) & 0x7ffu;
			uint8_t rxb[64];
			while (n > 0u) {
				uint32_t c = n > sizeof(rxb) ? (uint32_t)sizeof(rxb) : n;
				fifo_read(1u, rxb, c);
				for (uint32_t k = 0; k < c; k++) {
					if (rxb[k] == 'S' || rxb[k] == 's') {
						g_snap_req = 1;
					}
				}
				n -= c;
			}
			wr(u3, U3_RXCSR0(1u), (rxcsr & ~U3_RX_SENTSTALL) | U3_RX_RXPKTRDY);
		}
	}
}

static void
usb_send_raw_blocking(const uint8_t *data, uint32_t len)
{
	uint32_t off = 0;
	while (off < len && configured) {
		usb_poll_once();
		uint32_t txcsr = rd(u3, U3_TXCSR0(1u));
		if (!(txcsr & U3_TX_TXPKTRDY) && (txcsr & U3_TX_FIFOEMPTY)) {
			uint32_t maxp = is_hs ? 512u : 64u;
			uint32_t chunk = (len - off) > maxp ? maxp : (len - off);
			fifo_write(1u, data + off, chunk);
			wr(u3, U3_TXCSR0(1u), (rd(u3, U3_TXCSR0(1u)) & ~U3_TX_SENTSTALL) | U3_TX_TXPKTRDY);
			off += chunk;
		} else {
			delay(25);
		}
	}
}

static void
send_snapshot_565(void)
{
	static const char b64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	static const char hdr[] = "\r\n@@SNAP_BEGIN 540 1200 RLE565@@\r\n";
	static const char ftr[] = "\r\n@@SNAP_END@@\r\n";
	static const char fail[] = "\r\n@@SNAP_FAIL@@\r\n";

	if (!RedwoodFramebufferGrab565(g_snap_px, SNAP_W, SNAP_H)) {
		usb_send_raw_blocking((const uint8_t *)fail, (uint32_t)sizeof(fail) - 1u);
		return;
	}
	usb_send_raw_blocking((const uint8_t *)hdr, (uint32_t)sizeof(hdr) - 1u);

	/* Stream RLE565 -> base64 in 512-byte USB HS bursts with zero heap allocation */
	uint8_t out_buf[512];
	uint32_t out_n = 0;
	uint8_t b3[3];
	uint32_t b3_n = 0;
	uint32_t line_n = 0;

	const uint32_t total = SNAP_W * SNAP_H;
	uint32_t i = 0;
	while (i < total && configured) {
		/* Measure run of identical pixels */
		uint16_t p = g_snap_px[i];
		uint32_t run = 1u;
		while (i + run < total && run < 32767u && g_snap_px[i + run] == p) {
			run++;
		}
		uint8_t bytes[4];
		uint32_t bn = 0;
		uint16_t tok;
		if (run >= 2u) {
			tok = (uint16_t)(0x8000u | run);
			bytes[0] = (uint8_t)(tok & 0xffu);
			bytes[1] = (uint8_t)(tok >> 8);
			bytes[2] = (uint8_t)(p & 0xffu);
			bytes[3] = (uint8_t)(p >> 8);
			bn = 4u;
			i += run;
			for (uint32_t k = 0; k < bn; k++) {
				b3[b3_n++] = bytes[k];
				if (b3_n == 3u) {
					if (out_n + 6u > sizeof(out_buf)) {
						usb_send_raw_blocking(out_buf, out_n);
						out_n = 0;
					}
					out_buf[out_n++] = (uint8_t)b64[b3[0] >> 2];
					out_buf[out_n++] = (uint8_t)b64[((b3[0] & 3u) << 4) | (b3[1] >> 4)];
					out_buf[out_n++] = (uint8_t)b64[((b3[1] & 15u) << 2) | (b3[2] >> 6)];
					out_buf[out_n++] = (uint8_t)b64[b3[2] & 63u];
					b3_n = 0;
					line_n += 4u;
					if (line_n >= 76u) {
						out_buf[out_n++] = '\r';
						out_buf[out_n++] = '\n';
						line_n = 0;
					}
				}
			}
		} else {
			/* Literal packet: count up to 128 differing pixels */
			uint32_t lit = 1u;
			while (i + lit < total && lit < 128u) {
				if (i + lit + 1u < total && g_snap_px[i + lit] == g_snap_px[i + lit + 1u]) {
					break;
				}
				lit++;
			}
			uint8_t hdr2[2] = { (uint8_t)(lit & 0xffu), (uint8_t)(lit >> 8) };
			for (uint32_t k = 0; k < 2u + lit * 2u; k++) {
				uint8_t val = (k < 2u) ? hdr2[k] :
				    (((k - 2u) & 1u) == 0u ? (uint8_t)(g_snap_px[i + (k - 2u) / 2u] & 0xffu) :
				                             (uint8_t)(g_snap_px[i + (k - 2u) / 2u] >> 8));
				b3[b3_n++] = val;
				if (b3_n == 3u) {
					if (out_n + 6u > sizeof(out_buf)) {
						usb_send_raw_blocking(out_buf, out_n);
						out_n = 0;
					}
					out_buf[out_n++] = (uint8_t)b64[b3[0] >> 2];
					out_buf[out_n++] = (uint8_t)b64[((b3[0] & 3u) << 4) | (b3[1] >> 4)];
					out_buf[out_n++] = (uint8_t)b64[((b3[1] & 15u) << 2) | (b3[2] >> 6)];
					out_buf[out_n++] = (uint8_t)b64[b3[2] & 63u];
					b3_n = 0;
					line_n += 4u;
					if (line_n >= 76u) {
						out_buf[out_n++] = '\r';
						out_buf[out_n++] = '\n';
						line_n = 0;
					}
				}
			}
			i += lit;
		}
	}
	if (b3_n > 0u) {
		if (out_n + 8u > sizeof(out_buf)) {
			usb_send_raw_blocking(out_buf, out_n);
			out_n = 0;
		}
		uint8_t a = b3[0], b = (b3_n > 1u) ? b3[1] : 0u;
		out_buf[out_n++] = (uint8_t)b64[a >> 2];
		out_buf[out_n++] = (uint8_t)b64[((a & 3u) << 4) | (b >> 4)];
		out_buf[out_n++] = (b3_n > 1u) ? (uint8_t)b64[(b & 15u) << 2] : (uint8_t)'=';
		out_buf[out_n++] = (uint8_t)'=';
	}
	if (out_n > 0u) {
		usb_send_raw_blocking(out_buf, out_n);
	}
	usb_send_raw_blocking((const uint8_t *)ftr, (uint32_t)sizeof(ftr) - 1u);
}

static void
usb_serial_thread(__unused void *param, __unused wait_result_t wr_)
{
	static const char banner[] = "\r\n=== XNU LIVE USB SERIAL ONLINE (RMX2001 / MT6785T) ===\r\n";
	uint32_t tail = 0;
	int banner_sent = 0;

	u3 = ml_io_map(U3_PHYS, 0x4000);
	u2phy = ml_io_map(U2PHY_PHYS, 0x1000);
	infra = ml_io_map(INFRACFG_PHYS, 0x1000);
	if (!u3 || !u2phy || !infra) {
		return;
	}
	ssusb_bring_up();

	for (;;) {
		usb_poll_once();
		uint32_t txcsr = rd(u3, U3_TXCSR0(1u));
		if (configured && !(txcsr & U3_TX_TXPKTRDY) && (txcsr & U3_TX_FIFOEMPTY)) {
			uint32_t maxp = is_hs ? 512u : 64u;
			if (!banner_sent) {
				fifo_write(1u, (const uint8_t *)banner, (uint32_t)sizeof(banner) - 1u);
				wr(u3, U3_TXCSR0(1u), (rd(u3, U3_TXCSR0(1u)) & ~U3_TX_SENTSTALL) | U3_TX_TXPKTRDY);
				banner_sent = 1;
				uint32_t h = __atomic_load_n(&usb_tap_head, __ATOMIC_ACQUIRE);
				tail = h > USB_TAP_SIZE ? h - USB_TAP_SIZE : 0u;
			} else if (__atomic_exchange_n(&g_snap_req, 0, __ATOMIC_ACQ_REL)) {
				send_snapshot_565();
				continue;
			} else {
				uint32_t h = __atomic_load_n(&usb_tap_head, __ATOMIC_ACQUIRE);
				if (h - tail > USB_TAP_SIZE) {
					tail = h - USB_TAP_SIZE;
				}
				if (tail != h) {
					uint8_t pkt[512];
					uint32_t n = 0;
					while (n < maxp && tail != h) {
						char c = usb_tap_buf[tail & (USB_TAP_SIZE - 1u)];
						if (c == '\n') {
							if (n + 1u >= maxp) {
								break;
							}
							pkt[n++] = '\r';
						}
						pkt[n++] = (uint8_t)c;
						tail++;
					}
					if (n) {
						fifo_write(1u, pkt, n);
						wr(u3, U3_TXCSR0(1u), (rd(u3, U3_TXCSR0(1u)) & ~U3_TX_SENTSTALL) | U3_TX_TXPKTRDY);
					}
				} else {
					/* Idle with nothing queued: yield CPU cleanly to iOS */
					delay_for_interval(2u, NSEC_PER_MSEC);
					continue;
				}
			}
		}
		delay(configured ? 50 : 200);
	}
}

void
redwood_usbserial_init(void)
{
	uint32_t on = 1;
	thread_t th;

	(void)PE_parse_boot_argn("usbserial", &on, sizeof(on));
	if (on == 0) {
		return;
	}
	if (kernel_thread_start(usb_serial_thread, NULL, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "redwood-usbserial");
		thread_deallocate(th);
	}
}
