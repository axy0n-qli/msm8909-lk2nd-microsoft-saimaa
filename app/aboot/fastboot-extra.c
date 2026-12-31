#include <arch/ops.h>
#include <debug.h>
#include <dev/fbcon.h>
#include <malloc.h>
#include <mdp5.h>
#include <mmc.h>
#include <partition_parser.h>
#include <platform.h>
#include <platform/iomap.h>
#include <platform/timer.h>
#include <pm8x41_regulator.h>
#include <reg.h>
#include <smd.h>
#include <smem.h>
#include <stdlib.h>
#include <string.h>
#include <target.h>
#include "fastboot.h"

int diag_dryrun;
int diag_keepdisp;
void diag_info(const char *reason)
{
	if (diag_dryrun)
		fastboot_info(reason);
}

static void cmd_oem_dryboot(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];

	if (arg && arg[0] == '0')
		diag_dryrun = 0;
	else
		diag_dryrun = 1;
	snprintf(response, sizeof(response), "dryboot=%d", diag_dryrun);
	fastboot_info(response);
	fastboot_okay("");
}

static void cmd_oem_keepdisp(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];

	if (arg && arg[0] == '0')
		diag_keepdisp = 0;
	else
		diag_keepdisp = 1;
	snprintf(response, sizeof(response), "keepdisp=%d", diag_keepdisp);
	fastboot_info(response);
	fastboot_okay("");
}

static bool parse_write_args(const char *arg, uint32_t *addr, uint32_t *value)
{
	char *saveptr;
	char *args = strdup(arg);
	char *addr_str = strtok_r(args, " ", &saveptr);
	char *value_str = strtok_r(NULL, " ", &saveptr);

	if (!addr_str || !value_str) {
		free(args);
		return false;
	}

	*addr = atoi(addr_str);
	*value = atoi(value_str);
	free(args);
	return true;
}

/*
 * Parse up to max space-separated tokens as hex. Optional 0x prefix;
 * bare digit strings are also treated as hex (addresses and colors here
 * are overwhelmingly hex, unlike the atoi-based helpers above). Self-
 * contained: the freestanding LK build has no strtoul.
 */
static int parse_hex_tokens(const char *arg, uint32_t *vals, int max)
{
	int n = 0;
	const char *p = arg ? arg : "";

	while (n < max) {
		uint32_t v = 0;
		int digits = 0;

		while (*p == ' ')
			p++;
		if (!*p)
			break;
		if (p[0] == '0' && (p[1] == 'x' || p[1] == 'X'))
			p += 2;
		for (; *p; p++) {
			char c = *p;
			unsigned d;

			if (c >= '0' && c <= '9')
				d = c - '0';
			else if (c >= 'a' && c <= 'f')
				d = c - 'a' + 10;
			else if (c >= 'A' && c <= 'F')
				d = c - 'A' + 10;
			else
				break;
			v = v * 16 + d;
			digits++;
		}
		if (!digits)
			break;
		vals[n++] = v;
	}
	return n;
}

static void cmd_oem_readl(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];
	uint32_t addr = 0;

	addr = atoi(arg);
	snprintf(response, sizeof(response), "0x%08x\n", readl(addr));
	fastboot_info(response);

	fastboot_okay("");
}

static void cmd_oem_writel(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];
	uint32_t addr = 0, value = 0;

	if (!parse_write_args(arg, &addr, &value)) {
		fastboot_fail("");
		return;
	}

	writel(value, addr);

	fastboot_okay("");
}

static void cmd_oem_readb(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];
	uint32_t addr = 0;

	addr = atoi(arg);
	snprintf(response, sizeof(response), "0x%02x\n", readb(addr));
	fastboot_info(response);

	fastboot_okay("");
}

static void cmd_oem_writeb(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];
	uint32_t addr = 0, value = 0;

	if (!parse_write_args(arg, &addr, &value) || value > 0xff) {
		fastboot_fail("");
		return;
	}

	writeb(value, addr);

	fastboot_okay("");
}

static void cmd_oem_dump_partition(const char *arg, void *data, unsigned sz)
{
	struct partition_info part = partition_get_info(arg);
	int ret;

	if (!part.offset) {
		fastboot_fail("partition not found");
		return;
	}
	if (part.size > target_get_max_flash_size()) {
		fastboot_fail("partition too large");
		return;
	}

	if (mmc_read(part.offset, data, part.size)) {
		fastboot_fail("failed to read partition");
		return;
	}

	fastboot_stage(data, part.size);
	fastboot_okay("");
}

#if WITH_DEBUG_LOG_BUF
static void cmd_oem_lk_log(const char *arg, void *data, unsigned sz)
{
	fastboot_stage(lk_log_getbuf(), lk_log_getsize());
}
#endif

static void cmd_oem_screenshot(const char *arg, void *data, unsigned sz)
{
	struct fbcon_config *fb = fbcon_display();
	unsigned hdr;

	if (!fb) {
		fastboot_fail("display not initialized");
		return;
	}

	if (fb->format != FB_FORMAT_RGB888 || fb->bpp != 24) {
		fastboot_fail("unsupported fb format\n");
		return;
	}

	sz = fb->width * fb->height;
	if (sz % sizeof(uint64_t) != 0) {
		fastboot_fail("unsupported display resolution\n");
		return;
	}

	/* PPM image header, see http://netpbm.sourceforge.net/doc/ppm.html */
	hdr = sprintf(data, "P6\n\n%7u %7u\n255\n", fb->width, fb->height);
	ASSERT(hdr % sizeof(uint64_t) == 0);

	sz = fb->width * fb->height;

	/* PPM expects RGB but this seems to be BGR, so do some fancy swapping! */
	//memcpy(data + hdr, fb->base, sz * 3);
	rgb888_swap(fb->base, data + hdr, sz / sizeof(uint64_t));

	fastboot_stage(data, hdr + sz*3);
}

#define MDP_PP_SYNC_CONFIG_VSYNC	0x004
#define MDP_PP_AUTOREFRESH_CONFIG	0x030

static void mdp5_enable_auto_refresh(struct fbcon_config *fb)
{
	uint32_t vsync_count = 19200000 / (fb->height * 60); /* 60 fps */
	uint32_t mdss_mdp_rev = readl(MDP_HW_REV);
	uint32_t pp0_base;

	if (mdss_mdp_rev >= MDSS_MDP_HW_REV_105)
		pp0_base = REG_MDP(0x71000);
	else if (mdss_mdp_rev >= MDSS_MDP_HW_REV_102)
		pp0_base = REG_MDP(0x12D00);
	else
		pp0_base = REG_MDP(0x21B00);

	fb->update_start = NULL;
	thread_sleep(42);

	writel(vsync_count | BIT(19), pp0_base + MDP_PP_SYNC_CONFIG_VSYNC);
	writel(BIT(31) | 1, pp0_base + MDP_PP_AUTOREFRESH_CONFIG);
	writel(1, MDP_CTL_0_BASE + CTL_START);
}

static void cmd_oem_display_auto_refresh(const char *arg, void *data, unsigned sz)
{
	struct fbcon_config *fb = fbcon_display();

	if (!fb) {
		fastboot_fail("display not initialized");
		return;
	}

	if (!fb->update_start) {
		fastboot_fail("display auto-refresh seems already enabled?");
		return;
	}

	mdp5_enable_auto_refresh(fb);
	fastboot_okay("");
}

static void cmd_oem_reboot_edl(const char *arg, void *data, unsigned sz)
{
	if (set_download_mode(EMERGENCY_DLOAD)) {
		fastboot_fail("Failed to set emergency download mode");
		return;
	}

	fastboot_okay("");
	reboot_device(DLOAD);
}

/* Taken from Linux kernel: arch/arm/include/asm/cputype.h */
#define read_cpuid_ext(ext_reg)						\
	({								\
		unsigned int __val;					\
		__asm__("mrc	p15, 0, %0, c0, " ext_reg		\
		    : "=r" (__val));					\
		__val;							\
	})

#define fastboot_info_cpuid_ext(name, ext_reg)				\
	{								\
		char response[MAX_RSP_SIZE];				\
		snprintf(response, sizeof(response), #name " = %#x",	\
			 read_cpuid_ext(ext_reg));			\
		fastboot_info(response);				\
	}

static void cmd_oem_dump_cpuid(const char *arg, void *data, unsigned sz)
{
	fastboot_info_cpuid_ext(ID_PFR0, "c1, 0");
	fastboot_info_cpuid_ext(ID_PFR1, "c1, 1");
	fastboot_info_cpuid_ext(ID_PFR2, "c3, 4");
	fastboot_info_cpuid_ext(ID_DFR0, "c1, 2");
	fastboot_info_cpuid_ext(ID_DFR1, "c3, 5");
	fastboot_info_cpuid_ext(ID_AFR0, "c1, 3");
	fastboot_info_cpuid_ext(ID_MMFR0, "c1, 4");
	fastboot_info_cpuid_ext(ID_MMFR1, "c1, 5");
	fastboot_info_cpuid_ext(ID_MMFR2, "c1, 6");
	fastboot_info_cpuid_ext(ID_MMFR3, "c1, 7");
	fastboot_info_cpuid_ext(ID_MMFR4, "c2, 6");
	fastboot_info_cpuid_ext(ID_MMFR5, "c3, 6");
	fastboot_info_cpuid_ext(ID_ISAR0, "c2, 0");
	fastboot_info_cpuid_ext(ID_ISAR1, "c2, 1");
	fastboot_info_cpuid_ext(ID_ISAR2, "c2, 2");
	fastboot_info_cpuid_ext(ID_ISAR3, "c2, 3");
	fastboot_info_cpuid_ext(ID_ISAR4, "c2, 4");
	fastboot_info_cpuid_ext(ID_ISAR5, "c2, 5");
	fastboot_info_cpuid_ext(ID_ISAR6, "c2, 7");
	fastboot_okay("");
}

static void cmd_oem_dump_regulators(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];
	struct spmi_regulator *vreg = target_get_regulators();

	if (!vreg) {
		fastboot_fail("No regulators supported for this platform");
		return;
	}

	for (; vreg->name; ++vreg) {
		snprintf(response, sizeof(response), "%s: enabled: %d, voltage: %d mV (%s)",
			 vreg->name, regulator_is_enabled(vreg),
			 regulator_get_voltage(vreg), regulator_get_range_name(vreg));
		fastboot_info(response);
	}
	fastboot_okay("");
}

static void cmd_oem_dump_smd_rpm(const char *arg, void *data, unsigned sz)
{
	smd_channel_alloc_entry_t *entries;
	char response[MAX_RSP_SIZE];
	uint32_t size = 0;
	int ret, i;

	entries = smem_get_alloc_entry(SMEM_CHANNEL_ALLOC_TBL, &size);
	if (size != SMD_CHANNEL_ALLOC_MAX) {
		fastboot_fail("Failed to find smem channel alloc tbl");
		return;
	}

	for (i = 0; i < SMEM_NUM_SMD_STREAM_CHANNELS; i++) {
		smd_port_ctrl_info *info;

		if (!entries[i].name[0])
			continue;

		snprintf(response, sizeof(response),
			 "ch%d: %s, cid: %#x, flags: %#x, ref: %u",
			 i, entries[i].name, entries[i].cid, entries[i].ctype,
			 entries[i].ref_count);
		fastboot_info(response);

		/* Device hangs when reading other channel info */
		if ((entries[i].ctype & 0xff) != SMD_APPS_RPM)
			continue;

		size = 0;
		info = smem_get_alloc_entry(SMEM_SMD_BASE_ID + entries[i].cid,
					    &size);
		if (size != sizeof(*info)) {
			fastboot_info("Failed to find channel info");
			continue;
		}

		snprintf(response, sizeof(response),
			 "ch%d: tx state: %u, tx fstate: %u, rx state: %u, rx fstate: %u",
			 i, info->ch0.stream_state, info->ch0.state_updated,
			 info->ch1.stream_state, info->ch1.state_updated);
		fastboot_info(response);
	}

	fastboot_okay("");
}

#ifdef BOOT_ROM_BASE
static void cmd_oem_dump_boot_rom(const char *arg, void *data, unsigned sz)
{
	fastboot_info("NOTE: Device will reboot without special firmware!");

	for (uint32_t *buf = data, *m = (uint32_t*)BOOT_ROM_BASE;
	     m < (uint32_t*)BOOT_ROM_END; ++buf, ++m)
		*buf = *m;

	fastboot_stage(data, BOOT_ROM_END - BOOT_ROM_BASE);
	fastboot_okay("");
}
#endif

#ifdef APCS_BANKED_SAW2_BASE
#define SAW2_ID			0x04
#define SAW2_CFG		0x08
#define SAW2_SPM_CTL		0x30
#define SAW2_DLY		0x34
#define SAW2_SPM_PMIC_DATA	0x40
#define SAW2_VERSION		0xfd0

/* Only valid for v3.0 */
#define SAW2_VERSION_3_0	0x30000000
#define SAW2_SPM_SLP_SEQ_ENTRY	0x400

static void dump_saw2(const char *name, uintptr_t base)
{
	char response[MAX_RSP_SIZE];
	uint32_t version, id, num, i;

	version = readl(base + SAW2_VERSION);
	snprintf(response, sizeof(response),
		 "SAW2 %s (%#x) version: v%d.%d (%#x)", name, base,
		 (version >> 28) & 0xF, (version >> 16) & 0xFFF, version);
	fastboot_info(response);

	id = readl(base + SAW2_ID);
	snprintf(response, sizeof(response),
		 "id: %#x, cfg: %#x, spm-ctl: %#x, dly: %#x", id,
		 readl(base + SAW2_CFG),
		 readl(base + SAW2_SPM_CTL),
		 readl(base + SAW2_DLY));
	fastboot_info(response);

	num = (id >> 4) & 0b111; // NUM_PMIC_DATA
	if (num) {
		snprintf(response, sizeof(response), "PMIC DATA(%d):", num);
		fastboot_info(response);

		for (i = 0; i < num; ++i) {
			snprintf(response, sizeof(response), "\t%#x",
				 readl(base + SAW2_SPM_PMIC_DATA + (i * sizeof(uint32_t))));
			fastboot_info(response);
		}
	}

	// TODO: Dump more for other SAW2 versions as well
	if (version != SAW2_VERSION_3_0)
		return;

	num = (id >> 24) & 0xff; // NUM_SPM_ENTRY
	if (num) {
		uint32_t lines = ((num * sizeof(uint32_t)) + 8 - 1) / 8;
		uint8_t *buf = calloc(lines, 8);
		uint32_t *buf32 = (uint32_t*)buf;

		snprintf(response, sizeof(response), "SPM_ENTRY(%d):", num);
		fastboot_info(response);

		for (i = 0; i < num; ++i)
			buf32[i] = readl(base + SAW2_SPM_SLP_SEQ_ENTRY + (i * sizeof(uint32_t)));
		for (i = 0; i < lines; ++i) {
			snprintf(response, sizeof(response),
				 "\t%#02x %#02x %#02x %#02x %#02x %#02x %#02x %#02x",
				 buf[0], buf[1], buf[2], buf[3],
				 buf[4], buf[5], buf[6], buf[7]);
			fastboot_info(response);
			buf += 8;
		}
		free(buf32);
	}
}


static void cmd_oem_dump_saw2(const char *arg, void *data, unsigned sz)
{
	dump_saw2("CPU", APCS_BANKED_SAW2_BASE);

#ifdef APCS_L2_SAW2_BASE
	dump_saw2("L2", APCS_L2_SAW2_BASE);
#endif

	fastboot_okay("");
}
#endif

#ifdef RPM_DATA_RAM
static void cmd_oem_dump_rpm_data_ram(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];

	snprintf(response, sizeof(response), "rpm-rail-stats offset: %#x",
		 readl(RPM_DATA_RAM + 0x0c));
	fastboot_info(response);
	snprintf(response, sizeof(response), "rpm-sleep-stats offset: %#x",
		 readl(RPM_DATA_RAM + 0x14));
	fastboot_info(response);
	snprintf(response, sizeof(response), "rpm-log offset: %#x",
		 readl(RPM_DATA_RAM + 0x18));
	fastboot_info(response);
	snprintf(response, sizeof(response), "rpm free heap space: %d bytes",
		 readl(RPM_DATA_RAM + 0x1c));
	fastboot_info(response);

	fastboot_okay("");
}
#endif

static void cmd_oem_dumpmem(const char *arg, void *data, unsigned sz)
{
	uint32_t addr = 0, len = 0;

	if (!parse_write_args(arg, &addr, &len) || !len) {
		fastboot_fail("usage: oem dumpmem <addr> <len>");
		return;
	}
	fastboot_stage((const void *)addr, len);
}

#define FB_DEFAULT_ADDR  0x83200000u	/* reserved in the saimaa DTB */
#define FB_DEFAULT_BYTES (720u * 1280u * 4u)

/*
 * The UEFI scans out the splash from MDP_DMA_P_BUF_ADDR, which on saimaa is
 * 0x80400000. Loading the zImage at 0x80008000 and decompressing the kernel
 * there overwrites that buffer before Linux starts, so the display shows
 * random color noise. Copy the live splash to the DTB-reserved region and
 * point the still-running MDP DMA_P engine at it before loading the kernel.
 */
unsigned diag_fb_relocate(uint32_t dst, uint32_t bytes)
{
	uint32_t src = readl(MDP_DMA_P_BUF_ADDR);

	bytes &= ~3u;
	if (!src || !dst || !bytes || src == dst)
		return src;

	arch_clean_invalidate_cache_range((addr_t)src, bytes);
	memcpy((void *)(unsigned long)dst, (const void *)(unsigned long)src, bytes);
	arch_clean_invalidate_cache_range((addr_t)dst, bytes);
	writel(dst, MDP_DMA_P_BUF_ADDR);
	return src;
}

/* Preserve the UEFI framebuffer where the saimaa DTB expects it. */
void diag_fb_preserve(void)
{
	uint32_t src = diag_fb_relocate(FB_DEFAULT_ADDR, FB_DEFAULT_BYTES);

	if (src && src != FB_DEFAULT_ADDR)
		diag_keepdisp = 1;
}

/* oem movefb [dst] [bytes] [kick] — relocate the live scan-out buffer */
static void cmd_oem_movefb(const char *arg, void *data, unsigned sz)
{
	uint32_t vals[3];
	int nv = parse_hex_tokens(arg, vals, 3);
	uint32_t dst = (nv >= 1 && vals[0]) ? vals[0] : FB_DEFAULT_ADDR;
	uint32_t bytes = (nv >= 2 && vals[1]) ? vals[1] : FB_DEFAULT_BYTES;
	uint32_t src = diag_fb_relocate(dst, bytes);
	char response[MAX_RSP_SIZE];

	if (nv >= 3 && vals[2])
		writel(1, REG_MDP(0x0000C));	/* MDP_DMA_P_KICK */

	snprintf(response, sizeof(response),
		 "movefb src=%08x dst=%08x bytes=%u active=%08x",
		 src, dst, bytes, readl(MDP_DMA_P_BUF_ADDR));
	fastboot_info(response);
	fastboot_okay("");
}

/* oem fillfb [color] [addr] [bytes] — paint memory to eyeball a candidate fb */
static void cmd_oem_fillfb(const char *arg, void *data, unsigned sz)
{
	uint32_t vals[3];
	int nv = parse_hex_tokens(arg, vals, 3);
	volatile uint32_t *fb;
	uint32_t color, bytes, i;

	color = (nv >= 1 && vals[0]) ? vals[0] : 0x00ff00ff;
	fb = (nv >= 2 && vals[1])
		? (volatile uint32_t *)(unsigned long)vals[1]
		: (volatile uint32_t *)(unsigned long)FB_DEFAULT_ADDR;
	bytes = (nv >= 3 && vals[2]) ? vals[2] : FB_DEFAULT_BYTES;
	bytes &= ~3u;

	for (i = 0; i < bytes / 4; i++)
		fb[i] = color;
	arch_clean_invalidate_cache_range((addr_t)fb, bytes);
	fastboot_okay("");
}

/* oem fbstat [addr] [npix] — nonzero census of a candidate framebuffer */
static void cmd_oem_fbstat(const char *arg, void *data, unsigned sz)
{
	uint32_t vals[2];
	int nv = parse_hex_tokens(arg, vals, 2);
	volatile uint32_t *fb;
	uint32_t i, nz = 0, first = 0, last = 0;
	uint32_t sum = 0;
	char response[MAX_RSP_SIZE];
	uint32_t npix;

	fb = (nv >= 1 && vals[0])
		? (volatile uint32_t *)(unsigned long)vals[0]
		: (volatile uint32_t *)(unsigned long)FB_DEFAULT_ADDR;
	npix = (nv >= 2 && vals[1]) ? vals[1] : (FB_DEFAULT_BYTES / 4);

	arch_clean_invalidate_cache_range((addr_t)fb, npix * 4);
	for (i = 0; i < npix; i++) {
		uint32_t v = fb[i];
		if (v) {
			if (!nz)
				first = i;
			last = i;
			nz++;
			sum += v;
		}
	}
	snprintf(response, sizeof(response),
		 "fb @%08x nonzero=%u first=%u last=%u sum=%08x",
		 (uint32_t)(unsigned long)fb, nz, first, last, sum);
	fastboot_info(response);
	fastboot_okay("");
}

/*
 * oem scanfb <start> <end> [minrun]
 *
 * Hunt for the real scan-out buffer. Walks DRAM word by word and reports
 * every run of >= minrun identical nonzero words (default 64 words = 256
 * same-color pixels in a row). Solid logo squares beat that threshold by
 * orders of magnitude; ordinary RAM rarely produces runs that long, so the
 * candidate list stays short. Progress heartbeat every 1 MiB.
 */
#define SCANFB_MAX_CANDS 128
#define SCANFB_MAX_RANGE 0x20000000u	/* 512 MiB per call */

/*
 * True when the three color channels of a word are equal (black/white/gray
 * filler such as 0x00000000, 0xffffffff or 0xafafafaf). UI pixels like the
 * logo squares are chromatic; filtering grayscale kills nearly all noise.
 */
static bool scanfb_run_is_gray(uint32_t v)
{
	uint8_t r = v & 0xff;
	uint8_t g = (v >> 8) & 0xff;
	uint8_t b = (v >> 16) & 0xff;

	return r == g && g == b;
}

static void scanfb_report(uint32_t addr, uint32_t len, uint32_t val,
			  uint32_t *shown)
{
	char response[MAX_RSP_SIZE];

	if (*shown < SCANFB_MAX_CANDS) {
		snprintf(response, sizeof(response),
			 "cand %08x len=%u val=%08x", addr, len, val);
		fastboot_info(response);
		(*shown)++;
	}
}

static void cmd_oem_scanfb(const char *arg, void *data, unsigned sz)
{
	uint32_t vals[3];
	int nv = parse_hex_tokens(arg, vals, 3);
	char response[MAX_RSP_SIZE];
	uint32_t start, end, minrun;
	uint32_t run_start = 0, run_val = 0, run_len = 0;
	uint32_t cands = 0, shown = 0;
	volatile uint32_t *p, *pend;

	if (nv < 2 || !vals[0] || vals[1] <= vals[0]) {
		fastboot_fail("usage: oem scanfb <start> <end> [minrun]");
		return;
	}
	start = vals[0];
	end = vals[1];
	minrun = (nv >= 3 && vals[2]) ? vals[2] : 64;
	if (start < 0x80000000u || end > 0xc0000000u ||
	    end - start > SCANFB_MAX_RANGE) {
		fastboot_fail("range must sit inside DRAM 0x80000000..0xbfffffff, max 512M");
		return;
	}

	arch_clean_invalidate_cache_range(start, end - start);
	p = (volatile uint32_t *)(unsigned long)start;
	pend = (volatile uint32_t *)(unsigned long)end;

	for (; p < pend; p += 4) {
		uint32_t v = *p;

		if (v && v == run_val) {
			if (!run_len)
				run_start = (uint32_t)(unsigned long)p;
			run_len++;
		} else {
			if (run_len >= minrun && !scanfb_run_is_gray(run_val)) {
				scanfb_report(run_start, run_len, run_val, &shown);
				cands++;
			}
			run_val = v;
			run_len = v ? 1 : 0;
			run_start = (uint32_t)(unsigned long)p;
		}
		if (!((uint32_t)(unsigned long)p & 0xfffffu)) {
			snprintf(response, sizeof(response),
				 "scan @%08x cands=%u",
				 (uint32_t)(unsigned long)p, cands);
			fastboot_info(response);
		}
	}
	if (run_len >= minrun && !scanfb_run_is_gray(run_val)) {
		scanfb_report(run_start, run_len, run_val, &shown);
		cands++;
	}
	snprintf(response, sizeof(response),
		 "scan done range %08x-%08x cands=%u shown=%u",
		 start, end, cands, shown);
	fastboot_info(response);
	fastboot_okay("");
}

#ifdef MDP_BASE
/*
 * oem mdpstat - dump the MDP scan-out engine configuration. The DMA-P
 * buffer address register says which physical address the display
 * controller scans from *right now*: the real UEFI framebuffer base,
 * no guessing needed. Raw REG_MDP() offsets keep this independent of
 * per-target register headers (values verified against mdp4.c usage).
 */
static void cmd_oem_mdpstat(const char *arg, void *data, unsigned sz)
{
	char response[MAX_RSP_SIZE];
	uint32_t size = readl(REG_MDP(0x90004));
	uint32_t stride = readl(REG_MDP(0x9000C));
	uint32_t w = size & 0xffff, h = size >> 16;

	snprintf(response, sizeof(response),
		 "intf_sel=%08x intr_status=%08x dma_kick=%08x",
		 readl(REG_MDP(0x00038)), readl(REG_MDP(0x00054)),
		 readl(REG_MDP(0x0000C)));
	fastboot_info(response);
	snprintf(response, sizeof(response), "dma_p config=%08x op_mode=%08x",
		 readl(REG_MDP(0x90000)), readl(REG_MDP(0x90070)));
	fastboot_info(response);
	snprintf(response, sizeof(response), "fb base=%08x %ux%u stride=%u",
		 readl(REG_MDP(0x90008)), w, h, stride);
	fastboot_info(response);
	snprintf(response, sizeof(response),
		 "dsi en=%08x hsync=%08x vsync=%08x active=%08x",
		 readl(REG_MDP(0xE0000)), readl(REG_MDP(0xE0004)),
		 readl(REG_MDP(0xE0008)), readl(REG_MDP(0xE001C)));
	fastboot_info(response);
	snprintf(response, sizeof(response),
		 "rgb1 srcp0=%08x/%08x/%08x fmt=%08x",
		 readl(REG_MDP(0x40010)), readl(REG_MDP(0x40014)),
		 readl(REG_MDP(0x40018)), readl(REG_MDP(0x40050)));
	fastboot_info(response);
	fastboot_okay("");
}
#endif

static void cmd_oem_test_uninit(const char *arg, void *data, unsigned sz)
{
	fastboot_info("DIAG: target_uninit start");
	target_uninit();
	fastboot_info("DIAG: target_uninit done");
	fastboot_okay("");
}

static void cmd_oem_test_plat_uninit(const char *arg, void *data, unsigned sz)
{
	extern void platform_uninit(void);
	fastboot_info("DIAG: platform_uninit start");
	platform_uninit();
	fastboot_info("DIAG: platform_uninit done");
	fastboot_okay("");
}

static void cmd_oem_test_disp_off(const char *arg, void *data, unsigned sz)
{
	fastboot_info("DIAG: target_display_shutdown start");
	target_display_shutdown();
	fastboot_info("DIAG: target_display_shutdown done");
	fastboot_okay("");
}

static void cmd_oem_disp_on(const char *arg, void *data, unsigned sz)
{
	extern void diag_display_on(void);
	extern const char *diag_display_panel(void);
	char response[MAX_RSP_SIZE];

	fastboot_info("DIAG: target_display_init start");
	diag_display_on();
	snprintf(response, sizeof(response), "DIAG: target_display_init done panel='%s'",
		 diag_display_panel());
	fastboot_info(response);
	fastboot_okay("");
}

void fastboot_extra_register_commands(void) {
	fastboot_register("oem readl", cmd_oem_readl);
	fastboot_register("oem writel", cmd_oem_writel);
	fastboot_register("oem readb", cmd_oem_readb);
	fastboot_register("oem writeb", cmd_oem_writeb);

	fastboot_register("oem dump", cmd_oem_dump_partition);

#if WITH_DEBUG_LOG_BUF
	fastboot_register("oem lk_log", cmd_oem_lk_log);
#endif
#if DISPLAY_SPLASH_SCREEN
	fastboot_register("oem screenshot", cmd_oem_screenshot);
	fastboot_register("oem display-auto-refresh", cmd_oem_display_auto_refresh);
#endif

	fastboot_register("oem reboot-edl", cmd_oem_reboot_edl);
	fastboot_register("oem dump-cpuid", cmd_oem_dump_cpuid);
	fastboot_register("oem dump-regulators", cmd_oem_dump_regulators);
	fastboot_register("oem dump-smd-rpm", cmd_oem_dump_smd_rpm);
	fastboot_register("oem dryboot", cmd_oem_dryboot);
	fastboot_register("oem keepdisp", cmd_oem_keepdisp);
	fastboot_register("oem dumpmem", cmd_oem_dumpmem);
	fastboot_register("oem fillfb", cmd_oem_fillfb);
	fastboot_register("oem movefb", cmd_oem_movefb);
	fastboot_register("oem fbstat", cmd_oem_fbstat);
	fastboot_register("oem scanfb", cmd_oem_scanfb);
	fastboot_register("oem test-uninit", cmd_oem_test_uninit);
	fastboot_register("oem test-plat-uninit", cmd_oem_test_plat_uninit);
	fastboot_register("oem test-disp-off", cmd_oem_test_disp_off);
	fastboot_register("oem disp-on", cmd_oem_disp_on);
#ifdef MDP_BASE
	fastboot_register("oem mdpstat", cmd_oem_mdpstat);
#endif

#ifdef BOOT_ROM_BASE
	fastboot_register("oem dump-boot-rom", cmd_oem_dump_boot_rom);
#endif
#ifdef APCS_BANKED_SAW2_BASE
	fastboot_register("oem dump-saw2", cmd_oem_dump_saw2);
#endif
#ifdef RPM_DATA_RAM
	fastboot_register("oem dump-rpm-data-ram", cmd_oem_dump_rpm_data_ram);
#endif
}
