// SPDX-License-Identifier: GPL-2.0-or-later
// w8ring: the Web-888's two memory rings, which the FPGA writes (gateware/web888). /dev/w8ring:
//   read()                "<phys> <bytes> <phys> <bytes>\n": the network ring, the local ring
//   mmap at offset 0      the network ring, as ordinary pages, so that MSG_ZEROCOPY can send from it. The CPU's view of
//                         it is cached and never invalidated: only the network card reads it
//   mmap at offset 4 MB   the local ring, uncached: kbridge reads it
//   write(a whole .bit)   loads the FPGA through Linux's own Zynq driver (CONFIG_FPGA_MGR_ZYNQ_FPGA). The maker's kernel has
//                         /dev/xdevcfg instead; without either driver: EOPNOTSUPP
// Nothing else here touches the FPGA: whoever has the device open stops its rings before letting go.
#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/uaccess.h>
#include <linux/dma-mapping.h>
#include <linux/of.h>
#include <linux/vmalloc.h>
#include <linux/fpga/fpga-mgr.h>
#define ORD 10
#define NET_BYTES (PAGE_SIZE << ORD)
#define LOC_BYTES (1u << 20)
static struct page *pg;
static dma_addr_t net_dma, loc_dma;
static void *loc;
static struct miscdevice md;
static int w8_mmap(struct file *f, struct vm_area_struct *v)
{
	unsigned long n = v->vm_end - v->vm_start, o;
	int r;

	if (v->vm_pgoff == NET_BYTES >> PAGE_SHIFT) {
		if (n > LOC_BYTES)
			return -EINVAL;
		v->vm_pgoff = 0;
		return dma_mmap_coherent(md.this_device, v, loc, loc_dma, LOC_BYTES);
	}
	if (v->vm_pgoff || n > NET_BYTES)
		return -EINVAL;
	for (o = 0; o < n; o += PAGE_SIZE) {
		r = vm_insert_page(v, v->vm_start + o, pg + (o >> PAGE_SHIFT));
		if (r)
			return r;
	}
	return 0;
}
static ssize_t w8_read(struct file *f, char __user *u, size_t n, loff_t *p)
{
	char b[64];
	int l = scnprintf(b, sizeof(b), "0x%08x %lu 0x%08x %u\n", (u32)net_dma, (unsigned long)NET_BYTES, (u32)loc_dma, LOC_BYTES);

	return simple_read_from_buffer(u, n, p, b, l);
}
#if IS_REACHABLE(CONFIG_FPGA)
#define SYNC_PAD 32
/* a .bit is a header, padding, the sync word AA995566 and the configuration, big-endian; the driver takes what starts at
 * a word boundary and has each word's bytes swapped */
static ssize_t w8_write(struct file *f, const char __user *u, size_t n, loff_t *p)
{
	struct fpga_image_info *info;
	struct fpga_manager *mgr;
	struct device_node *np;
	size_t s, i, len;
	int r = -EINVAL;
	u8 *b;
	u32 *w;

	if (n < 4096 || n > 8u << 20)
		return -EINVAL;
	b = vmalloc(n);
	if (!b)
		return -ENOMEM;
	if (copy_from_user(b, u, n)) {
		r = -EFAULT;
		goto e1;
	}
	for (s = SYNC_PAD; s < 1024; s++)
		if (b[s] == 0xaa && b[s + 1] == 0x99 && b[s + 2] == 0x55 && b[s + 3] == 0x66)
			break;
	if (s == 1024)
		goto e1;
	s -= SYNC_PAD;
	len = (n - s) & ~3ul;
	memmove(b, b + s, len);
	for (w = (u32 *)b, i = 0; i < SYNC_PAD / 4; i++)	/* (the header's end may be in there) */
		w[i] = 0xffffffff;
	for (; i < len / 4; i++)
		w[i] = swab32(w[i]);

	np = of_find_compatible_node(NULL, NULL, "xlnx,zynq-devcfg-1.0");
	if (!np) {
		r = -ENODEV;
		goto e1;
	}
	mgr = of_fpga_mgr_get(np);
	of_node_put(np);
	if (IS_ERR(mgr)) {
		r = PTR_ERR(mgr);
		goto e1;
	}
	info = fpga_image_info_alloc(&mgr->dev);
	if (!info) {
		r = -ENOMEM;
		goto e2;
	}
	info->buf = b;
	info->count = len;
	r = fpga_mgr_lock(mgr);
	if (!r) {
		r = fpga_mgr_load(mgr, info);
		fpga_mgr_unlock(mgr);
	}
	fpga_image_info_free(info);
e2:	fpga_mgr_put(mgr);
e1:	vfree(b);
	return r ? r : n;
}
#else
static ssize_t w8_write(struct file *f, const char __user *u, size_t n, loff_t *p)
{
	return -EOPNOTSUPP;
}
#endif
static const struct file_operations fo = { .owner = THIS_MODULE, .mmap = w8_mmap, .read = w8_read, .write = w8_write };
static struct miscdevice md = { .minor = MISC_DYNAMIC_MINOR, .name = "w8ring", .fops = &fo, .mode = 0600 };
static int __init w8_init(void)
{
	struct device *d;
	int r;

	pg = alloc_pages(GFP_KERNEL | __GFP_COMP | __GFP_ZERO | __GFP_NOWARN, ORD);
	if (!pg)
		return -ENOMEM;
	r = misc_register(&md);
	if (r)
		goto e1;
	d = md.this_device;
	r = dma_coerce_mask_and_coherent(d, DMA_BIT_MASK(32));
	if (r)
		goto e2;
	loc = dma_alloc_coherent(d, LOC_BYTES, &loc_dma, GFP_KERNEL);
	if (!loc) {
		r = -ENOMEM;
		goto e2;
	}
	/* write back the zeroes, so that no dirty line lands on the FPGA's data later */
	net_dma = dma_map_page(d, pg, 0, NET_BYTES, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(d, net_dma)) {
		r = -EIO;
		goto e3;
	}
	pr_info("w8ring: %lu bytes at 0x%08x, %u at 0x%08x\n", (unsigned long)NET_BYTES, (u32)net_dma, LOC_BYTES, (u32)loc_dma);
	return 0;
e3:	dma_free_coherent(d, LOC_BYTES, loc, loc_dma);
e2:	misc_deregister(&md);
e1:	__free_pages(pg, ORD);
	return r;
}
static void __exit w8_exit(void)
{
	dma_unmap_page(md.this_device, net_dma, NET_BYTES, DMA_BIDIRECTIONAL);
	dma_free_coherent(md.this_device, LOC_BYTES, loc, loc_dma);
	misc_deregister(&md);
	__free_pages(pg, ORD);
}
module_init(w8_init);
module_exit(w8_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("kiwi-offload: the Web-888's memory rings");
