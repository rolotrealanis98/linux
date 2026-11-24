// SPDX-License-Identifier: GPL-2.0-only
/*
 * N1 crash logs, copied to host memory by the N1's own diagnostics DMA engine (WDMA).
 *
 * Every N1 subsystem keeps a crash-log table in N1 memory: CTRL (0), Wi-Fi (1) and Bluetooth (2).
 * Function 0's config space names each one (address, size at 0xf94/0xf98, 0xf9c/0xfa0,
 * 0xfa4/0xfa8). On the J716s they read 0x4acfd000 + 0x20, 0x4ad8c000 + 0x74 and
 * 0x4ad84000 + 0x50 with the firmware running: a 0x14-byte header (le64 magic 0x1512ae10,
 * le32 version, le32 count) and one 0xc-byte item per core (le32 address, le32 length, le32
 * id), 1, 8 and 5 items. Each item is that core's crash log; on a crash it starts with le32
 * 'EHLC' (0x434c4845) and its size at 8, then sections from 0x20 (le32 tag, le32, le32 version,
 * le32 size); a 'Cstr' section (tag 0x43737472, version 0x101) holds the crash string at 0x14
 * when bit 0 of byte 0x10 is set. Item ids 0..14 name the cores: CTRL, COEX, BTMAIN, BTS, BT2G,
 * BT5G, BTLPS, WFTX, WFRX, WFMAIN, WFSC, WFL2G, WFL5G, WFP5G, WFP2G.
 *
 * macOS 27.3 (CentauriControl, CentauriControlDiagnosticControllerWDMA) never reads that memory
 * with the CPU: reading it through BAR4 is a debug path behind the boot-arg
 * centauri-crashlog-coredump-via-mmio. The host builds a chain of 32-byte WDMA nodes in host
 * memory, loads the first node and the chain's page into function 0's BAR0 0x2000 block, and
 * the N1 copies its memory into a host buffer and writes watermarks behind each run. The host
 * only writes registers (posted) and reads its own memory, so nothing it does can stall on a
 * halted N1 or a link in a bad state. That is what this does, once per firmware boot, when Wi-Fi
 * reports a firmware that left its running stage, before the reset after the halt.
 *
 * Node: le32 src lo, src hi (bits 32-39), dst lo, dst hi, control, link, 0, 0. N1 addresses
 * have hi 0; a host DMA address is its bus address + 4 GiB. Control 0x50a | (length - 1) << 16
 * copies up to 64 KiB. Link 0x1b5900 | index chains to the node at page + index * 16;
 * 0x1b5800 ends the chain. Watermark node: copies 8 bytes host to host.
 * Registers (function 0 BAR0): 0x2000 run (1) / abort (0x10000), 0x2008 interrupt status,
 * 0x200c error status (0x60 clears), 0x2050 0x10000, 0x2080/0x2084 the chain's 4 KiB page,
 * 0x2200..0x2214 the first node (src lo, hi, dst lo, hi, control, link).
 *
 * The result stays (one N1 per machine) until the next crash log or the module goes, through
 * the reset: debugfs centauri/halt_info (text), halt_crashlog (records of le32 N1 address, le32
 * length, bytes: the three tables, then each item) and halt_scratch (Wi-Fi's 5 MiB alpha scratch
 * area, host memory), the files contrib/omarchy-mac/airdrop/n1-crashlog.py decodes. Writing 1
 * to centauri/crashlog_collect (root) copies the logs now from a running N1, as a test.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "centauri_t6050.h"

#define CL_SUBSYSTEMS 3
#define CL_TABLE_MAX 0x400
#define CL_ITEMS_MAX 8
#define CL_ITEM_MAX 0x80000
#define CL_TOTAL_MAX SZ_8M
#define CL_MAGIC 0x1512ae10ULL
#define CL_LOG_MAGIC 0x434c4845
#define CL_CSTR 0x43737472

#define WDMA_RUN 0x2000
#define WDMA_INTR 0x2008
#define WDMA_ERROR 0x200c
#define WDMA_CONFIG 0x2050
#define WDMA_PAGE_LO 0x2080
#define WDMA_PAGE_HI 0x2084
#define WDMA_NODE 0x2200
#define WDMA_HOST BIT_ULL(32)
#define WDMA_NODES_MAX 126
#define WDMA_CTRL 0x50a
#define WDMA_LINK 0x1b5900
#define WDMA_END 0x1b5800

/* Buffer: the node page, the watermark slots, then the data. */
#define BUF_SLOTS 0x1000
#define BUF_DATA 0x2000

static bool crashlog_wdma = true;
module_param(crashlog_wdma, bool, 0644);
MODULE_PARM_DESC(crashlog_wdma, "On a firmware halt, have the N1 DMA its crash logs to the host (default on)");

static const char *const cl_cpu[] = {
	"CTRL", "COEX", "BTMAIN", "BTS", "BT2G", "BT5G", "BTLPS", "WFTX",
	"WFRX", "WFMAIN", "WFSC", "WFL2G", "WFL5G", "WFP5G", "WFP2G",
};
static const char *const cl_subsystem[CL_SUBSYSTEMS] = { "CTRL", "Wi-Fi", "Bluetooth" };

struct cl_node {
	__le32 src_lo, src_hi, dst_lo, dst_hi, control, link, reserved[2];
};

struct cl_item {
	u32 address, length, id;
};

/* One N1 per machine, and the result has to outlive the functions' reset. */
static DEFINE_MUTEX(cl_lock);
static struct centauri_t6050 *cl_dev;	/* for cl_work; set and cleared under cl_lock */
static u32 cl_table_addr[CL_SUBSYSTEMS], cl_table_size[CL_SUBSYSTEMS];
static bool cl_done;			/* this firmware boot's logs were taken */
static char cl_why[48];
static struct work_struct cl_work;
static char cl_info[4096];
static size_t cl_info_len;
static void *cl_log, *cl_scratch;
static struct debugfs_blob_wrapper cl_info_blob, cl_log_blob, cl_scratch_blob;

__printf(1, 2) static void cl_say(const char *fmt, ...)
{
	va_list args;

	va_start(args, fmt);
	cl_info_len += vscnprintf(cl_info + cl_info_len, sizeof(cl_info) - cl_info_len, fmt, args);
	va_end(args);
}

struct cl_buf {
	struct device *dev;
	void *va;
	dma_addr_t dma;
	size_t size;
	unsigned int nodes;
};

static u64 cl_host(struct cl_buf *b, size_t offset)
{
	return b->dma + offset + WDMA_HOST;
}

static void cl_node(struct cl_buf *b, u64 src, u64 dst, u32 control)
{
	struct cl_node *n = b->va + b->nodes * sizeof(*n);

	n->src_lo = cpu_to_le32(lower_32_bits(src));
	n->src_hi = cpu_to_le32(upper_32_bits(src) & 0xff);
	n->dst_lo = cpu_to_le32(lower_32_bits(dst));
	n->dst_hi = cpu_to_le32(upper_32_bits(dst) & 0xff);
	n->control = cpu_to_le32(control);
	/* Chains to the next node; the last one is ended in cl_run() */
	n->link = cpu_to_le32(WDMA_LINK | ((b->nodes + 1) * sizeof(*n) / 16));
	b->nodes++;
}

/* A watermark: the N1 copies slot[0] (a pattern) to slot[1] once it gets that far. */
static void cl_watermark(struct cl_buf *b, unsigned int slot, u64 pattern)
{
	__le64 *s = b->va + BUF_SLOTS + slot * 16;

	s[0] = cpu_to_le64(pattern);
	s[1] = 0;
	cl_node(b, cl_host(b, BUF_SLOTS + slot * 16), cl_host(b, BUF_SLOTS + slot * 16 + 8),
		WDMA_CTRL | 7 << 16);
}

static bool cl_watermark_seen(struct cl_buf *b, unsigned int slot)
{
	__le64 *s = b->va + BUF_SLOTS + slot * 16;

	return READ_ONCE(s[1]) == READ_ONCE(s[0]);
}

/* Copy: N1 address to host buffer offset, in nodes of at most 64 KiB. */
static int cl_copy(struct cl_buf *b, u32 address, size_t offset, u32 length)
{
	while (length) {
		u32 chunk = min_t(u32, length, SZ_64K);

		if (b->nodes >= WDMA_NODES_MAX - 1)
			return -E2BIG;
		cl_node(b, address, cl_host(b, offset), WDMA_CTRL | (chunk - 1) << 16);
		address += chunk;
		offset += chunk;
		length -= chunk;
	}
	return 0;
}

static int cl_alloc(struct cl_buf *b, struct device *dev, size_t data)
{
	b->dev = dev;
	b->size = PAGE_ALIGN(BUF_DATA + data);
	b->nodes = 0;
	b->va = dma_alloc_coherent(dev, b->size, &b->dma, GFP_KERNEL);
	if (!b->va)
		return -ENOMEM;
	/* The N1 sees host memory 4 GiB up, 40 bits wide; the page index field needs 4 KiB pages */
	if (b->dma + b->size + WDMA_HOST > BIT_ULL(40) || (b->dma & (SZ_4K - 1))) {
		dma_free_coherent(dev, b->size, b->va, b->dma);
		b->va = NULL;
		return -ERANGE;
	}
	memset(b->va, 0, b->size);
	return 0;
}

/*
 * Run the chain (a chain watermark in slot 0 first, a watermark in slot 1 last). Writes only.
 * Returns 0 once the last watermark landed, -ETIMEDOUT (and the buffer must be kept: the
 * engine's state is not read back) otherwise.
 */
static int cl_run(struct centauri_t6050 *c, struct cl_buf *b, unsigned int timeout_ms)
{
	void __iomem *bar = c->bar;
	struct cl_node *first = b->va, *last;
	u64 page = cl_host(b, 0);
	unsigned long end;

	cl_watermark(b, 1, 0xa5a5a5a55a5a0000ULL | 1);
	last = b->va + (b->nodes - 1) * sizeof(*last);
	last->link = cpu_to_le32(WDMA_END);
	dma_wmb();

	/* As RecoverWDMA, ForceClearWDMAErrors and ClearWDMAIntr do before a start */
	writel(0x10000, bar + WDMA_RUN);
	usleep_range(1000, 2000);
	writel(0x60, bar + WDMA_ERROR);
	writel(0x10000, bar + WDMA_INTR);
	writel(0x10001, bar + WDMA_INTR);
	/* StartWDMAConfig: the chain's page, the first node, go */
	writel(0x10000, bar + WDMA_CONFIG);
	writel(lower_32_bits(page) & ~(SZ_4K - 1), bar + WDMA_PAGE_LO);
	writel(upper_32_bits(page) & 0xff, bar + WDMA_PAGE_HI);
	writel(le32_to_cpu(first->src_lo), bar + WDMA_NODE + 0x0);
	writel(le32_to_cpu(first->src_hi), bar + WDMA_NODE + 0x4);
	writel(le32_to_cpu(first->dst_lo), bar + WDMA_NODE + 0x8);
	writel(le32_to_cpu(first->dst_hi), bar + WDMA_NODE + 0xc);
	writel(le32_to_cpu(first->control), bar + WDMA_NODE + 0x10);
	writel(le32_to_cpu(first->link), bar + WDMA_NODE + 0x14);
	writel(1, bar + WDMA_RUN);

	end = jiffies + msecs_to_jiffies(timeout_ms);
	while (!cl_watermark_seen(b, 1)) {
		if (time_after(jiffies, end))
			break;
		usleep_range(1000, 2000);
	}
	dma_rmb();
	/* ClearWDMA */
	writel(0, bar + WDMA_RUN);
	for (unsigned int r = 0; r < 6; r++)
		writel(0, bar + WDMA_NODE + 4 * r);
	writel(0, bar + WDMA_CONFIG);
	writel(0, bar + WDMA_PAGE_LO);
	writel(0, bar + WDMA_PAGE_HI);
	if (cl_watermark_seen(b, 1))
		return 0;
	cl_say("WDMA: no last watermark after %u ms (chain start %s); buffer kept\n", timeout_ms,
	       cl_watermark_seen(b, 0) ? "seen" : "not seen");
	return -ETIMEDOUT;
}

static void cl_free(struct cl_buf *b, bool done)
{
	/* An engine that did not finish may still write: its buffer stays mapped for good */
	if (b->va && done)
		dma_free_coherent(b->dev, b->size, b->va, b->dma);
	b->va = NULL;
}

/* The 'Cstr' crash strings of one core's log, joined with " - ". */
static void cl_reason(const u8 *log, u32 length, char *out, size_t size)
{
	u32 total, offset = 0x20;

	out[0] = 0;
	if (length < 0x51 || get_unaligned_le32(log) != CL_LOG_MAGIC)
		return;
	total = min(get_unaligned_le32(log + 8), length);
	while (offset + 0x30 < total) {
		const u8 *s = log + offset;
		u32 sz = get_unaligned_le32(s + 0xc);

		if (sz < 0x10 || offset + sz > total)
			break;
		if (get_unaligned_le32(s) == CL_CSTR && get_unaligned_le32(s + 8) == 0x101 &&
		    sz >= 0x15 && (s[0x10] & 1)) {
			size_t used = strlen(out);

			scnprintf(out + used, size - used, "%s%.*s", used ? " - " : "",
				  (int)strnlen((const char *)s + 0x14, sz - 0x15),
				  (const char *)s + 0x14);
		}
		offset += sz;
	}
}

static void cl_collect(struct centauri_t6050 *c, const char *why)
{
	struct device *dev = &c->pdev->dev;
	struct cl_item items[CL_SUBSYSTEMS][CL_ITEMS_MAX];
	unsigned int count[CL_SUBSYSTEMS] = {}, total_items = 0;
	size_t offset, data = 0, used = 0;
	struct cl_buf b = {};
	unsigned int s, i;
	u8 *log = NULL;
	int ret;

	/* The previous result goes: its files read empty first */
	cl_log_blob.size = cl_scratch_blob.size = cl_info_blob.size = 0;
	vfree(cl_log);
	vfree(cl_scratch);
	cl_log = cl_scratch = NULL;
	cl_info_len = 0;
	cl_say("N1 crash log: %s\n", why);
	for (s = 0; s < CL_SUBSYSTEMS; s++)
		cl_say("%s table: %#x + %#x\n", cl_subsystem[s], cl_table_addr[s], cl_table_size[s]);

	/* Wi-Fi's alpha scratch area is host memory: a plain copy */
	cl_scratch = vmalloc(CEN_ALPHA_SCRATCH_SIZE);
	if (cl_scratch && centauri_t6050_wifi_copy_scratch(c, cl_scratch, CEN_ALPHA_SCRATCH_SIZE)) {
		cl_scratch_blob.data = cl_scratch;
		cl_scratch_blob.size = CEN_ALPHA_SCRATCH_SIZE;
	}

	if (!READ_ONCE(crashlog_wdma)) {
		cl_say("WDMA: off (crashlog_wdma=0)\n");
		goto out;
	}
	/* Run 1: the three tables */
	ret = cl_alloc(&b, dev, CL_SUBSYSTEMS * CL_TABLE_MAX);
	if (ret) {
		cl_say("WDMA: no buffer: %d\n", ret);
		goto out;
	}
	cl_watermark(&b, 0, 0xa5a5a5a55a5a5a5aULL);
	for (s = 0; s < CL_SUBSYSTEMS; s++)
		if (cl_table_addr[s] && cl_table_size[s] >= 0x14 && cl_table_size[s] <= CL_TABLE_MAX)
			cl_copy(&b, cl_table_addr[s], BUF_DATA + s * CL_TABLE_MAX, cl_table_size[s]);
	ret = cl_run(c, &b, 1000);
	if (ret) {
		cl_free(&b, false);
		goto out;
	}
	for (s = 0; s < CL_SUBSYSTEMS; s++) {
		const u8 *t = b.va + BUF_DATA + s * CL_TABLE_MAX;
		u32 size = cl_table_size[s], n;

		if (!cl_table_addr[s] || size < 0x14 || size > CL_TABLE_MAX)
			continue;
		used += 8 + size;
		n = get_unaligned_le32(t + 0xc);
		if (get_unaligned_le64(t) != CL_MAGIC || !n || n > CL_ITEMS_MAX ||
		    0x14 + n * 0xc > size) {
			cl_say("%s table: not valid (magic %#llx, %u logs)\n", cl_subsystem[s],
			       get_unaligned_le64(t), n);
			continue;
		}
		cl_say("%s table: version %u, %u logs\n", cl_subsystem[s], get_unaligned_le32(t + 8), n);
		for (i = 0; i < n; i++) {
			struct cl_item *it = &items[s][count[s]];

			it->address = get_unaligned_le32(t + 0x14 + i * 0xc);
			it->length = get_unaligned_le32(t + 0x18 + i * 0xc);
			it->id = get_unaligned_le32(t + 0x1c + i * 0xc);
			cl_say("  %s %s: %#x + %#x\n", cl_subsystem[s],
			       it->id < ARRAY_SIZE(cl_cpu) ? cl_cpu[it->id] : "?", it->address,
			       it->length);
			if (!it->address || !it->length || it->length >= CL_ITEM_MAX ||
			    used + data + 8 + it->length > CL_TOTAL_MAX)
				continue;
			data += 8 + it->length;
			count[s]++;
			total_items++;
		}
	}
	/* Records: the tables, then each log (le32 N1 address, le32 length, bytes) */
	log = vzalloc(used + data);
	if (!log) {
		used = 0;
		cl_free(&b, true);
		goto out;
	}
	used = 0;
	for (s = 0; s < CL_SUBSYSTEMS; s++) {
		u32 size = cl_table_size[s];

		if (!cl_table_addr[s] || size < 0x14 || size > CL_TABLE_MAX)
			continue;
		put_unaligned_le32(cl_table_addr[s], log + used);
		put_unaligned_le32(size, log + used + 4);
		memcpy(log + used + 8, b.va + BUF_DATA + s * CL_TABLE_MAX, size);
		used += 8 + size;
	}
	data = 0;
	for (s = 0; s < CL_SUBSYSTEMS; s++)
		for (i = 0; i < count[s]; i++)
			data += ALIGN(items[s][i].length, 64);
	cl_free(&b, true);
	if (!total_items)
		goto keep;

	/* Run 2: every core's log */
	ret = cl_alloc(&b, dev, data);
	if (ret) {
		cl_say("WDMA: no buffer for %zu bytes: %d\n", data, ret);
		goto keep;
	}
	cl_watermark(&b, 0, 0xa5a5a5a55a5a5a5aULL);
	offset = BUF_DATA;
	for (s = 0; s < CL_SUBSYSTEMS; s++)
		for (i = 0; i < count[s]; i++) {
			if (cl_copy(&b, items[s][i].address, offset, items[s][i].length)) {
				count[s] = i;
				break;
			}
			offset += ALIGN(items[s][i].length, 64);
		}
	ret = cl_run(c, &b, 3000);
	if (ret) {
		cl_free(&b, false);
		goto keep;
	}
	offset = BUF_DATA;
	for (s = 0; s < CL_SUBSYSTEMS; s++)
		for (i = 0; i < count[s]; i++) {
			const struct cl_item *it = &items[s][i];
			const u8 *l = b.va + offset;
			const char *cpu = it->id < ARRAY_SIZE(cl_cpu) ? cl_cpu[it->id] : "?";
			char reason[256];

			put_unaligned_le32(it->address, log + used);
			put_unaligned_le32(it->length, log + used + 4);
			memcpy(log + used + 8, l, it->length);
			used += 8 + it->length;
			offset += ALIGN(it->length, 64);
			if (get_unaligned_le32(l) != CL_LOG_MAGIC)
				continue;
			cl_reason(l, it->length, reason, sizeof(reason));
			cl_say("%s %s: crash log, %u bytes: \"%s\"\n", cl_subsystem[s], cpu,
			       get_unaligned_le32(l + 8), reason);
			dev_err(dev, "N1 %s %s crash log: \"%s\"\n", cl_subsystem[s], cpu, reason);
		}
	cl_free(&b, true);
keep:
	cl_log = log;
	cl_log_blob.data = log;
	cl_log_blob.size = used;
out:
	cl_info_blob.data = cl_info;
	cl_info_blob.size = cl_info_len;
	dev_err(dev, "N1 crash logs taken (%s): %zu bytes; debugfs centauri/halt_info, halt_crashlog, halt_scratch\n",
		why, used);
}

static void cl_worker(struct work_struct *work)
{
	mutex_lock(&cl_lock);
	if (cl_dev && !cl_done) {
		cl_done = true;
		cl_collect(cl_dev, cl_why);
	}
	mutex_unlock(&cl_lock);
}

/*
 * Wi-Fi is up (firmware running): note where the crash-log tables are. Config space is read
 * here, with the N1 healthy, and never after a halt.
 */
void centauri_t6050_crashlog_start(struct centauri_t6050 *c)
{
	unsigned int s;

	flush_work(&cl_work);
	mutex_lock(&cl_lock);
	for (s = 0; s < CL_SUBSYSTEMS; s++) {
		pci_read_config_dword(c->pdev, 0xf94 + 8 * s, &cl_table_addr[s]);
		pci_read_config_dword(c->pdev, 0xf98 + 8 * s, &cl_table_size[s]);
	}
	cl_dev = c;
	cl_done = false;
	mutex_unlock(&cl_lock);
	dev_dbg(&c->pdev->dev, "N1 crash-log tables: %#x + %#x, %#x + %#x, %#x + %#x\n",
		cl_table_addr[0], cl_table_size[0], cl_table_addr[1], cl_table_size[1],
		cl_table_addr[2], cl_table_size[2]);
}

/* Wi-Fi goes: a crash-log copy in progress finishes first (it reads Wi-Fi's scratch area). */
void centauri_t6050_crashlog_stop(struct centauri_t6050 *c)
{
	flush_work(&cl_work);
	mutex_lock(&cl_lock);
	if (cl_dev == c)
		cl_dev = NULL;
	mutex_unlock(&cl_lock);
}

/*
 * The fault recovery confirmed that the firmware stopped, and restarts the N1 next: take its
 * crash logs, once per boot. Only queues; the quiesce before the restart waits for it
 * (centauri_t6050_crashlog_stop()). The caller checked that the link is up: from a link that
 * is gone nothing comes back.
 */
void centauri_t6050_crashlog_halt(struct centauri_t6050 *c, const char *why)
{
	if (READ_ONCE(cl_done) || READ_ONCE(cl_dev) != c)
		return;
	if (work_pending(&cl_work))
		return;
	strscpy(cl_why, why, sizeof(cl_why));
	queue_work(system_unbound_wq, &cl_work);
}

static ssize_t collect_write(struct file *file, const char __user *ubuf, size_t count,
			     loff_t *ppos)
{
	bool go;
	int ret = kstrtobool_from_user(ubuf, count, &go);

	if (ret)
		return ret;
	if (!go)
		return count;
	flush_work(&cl_work);
	mutex_lock(&cl_lock);
	if (cl_dev)
		cl_collect(cl_dev, "debugfs crashlog_collect");
	else
		ret = -ENODEV;
	mutex_unlock(&cl_lock);
	return ret ?: count;
}

static const struct file_operations collect_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = collect_write,
	.llseek = noop_llseek,
};

void centauri_t6050_crashlog_init(struct dentry *debugfs)
{
	INIT_WORK(&cl_work, cl_worker);
	debugfs_create_blob("halt_info", 0400, debugfs, &cl_info_blob);
	debugfs_create_blob("halt_crashlog", 0400, debugfs, &cl_log_blob);
	debugfs_create_blob("halt_scratch", 0400, debugfs, &cl_scratch_blob);
	debugfs_create_file("crashlog_collect", 0200, debugfs, NULL, &collect_fops);
}

/* After the debugfs files are gone */
void centauri_t6050_crashlog_exit(void)
{
	cancel_work_sync(&cl_work);
	vfree(cl_log);
	vfree(cl_scratch);
	cl_log = cl_scratch = NULL;
}
