// SPDX-License-Identifier: MIT
/* Opt-in Tegra194 internal GV11B (0x15b, nvidia,gv11b) platform driver shim. */
#ifdef NV_RS_PLATFORM_HOST_FIXTURE
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
typedef int32_t s32;
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint64_t resource_size_t;
#define __iomem
#define __init
#define __exit
#ifndef ENOENT
#define ENOENT 2
#endif
#ifndef EIO
#define EIO 5
#endif
#ifndef ENXIO
#define ENXIO 6
#endif
#ifndef ENOMEM
#define ENOMEM 12
#endif
#ifndef ENODEV
#define ENODEV 19
#endif
#ifndef EINVAL
#define EINVAL 22
#endif
#ifndef ENOSPC
#define ENOSPC 28
#endif
#ifndef ERANGE
#define ERANGE 34
#endif
#ifndef ETIMEDOUT
#define ETIMEDOUT 110
#endif
#ifndef U32_MAX
#define U32_MAX UINT32_MAX
#endif
#ifndef GFP_KERNEL
#define GFP_KERNEL 0
#endif
#ifndef IORESOURCE_MEM
#define IORESOURCE_MEM 0x00000200U
#endif
#define DMA_BIT_MASK(bits) ((bits) == 64 ? UINT64_MAX : ((1ULL << (bits)) - 1ULL))
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v, n) ((v) = (n))
#define IS_ERR(ptr) ((uintptr_t)(ptr) >= (uintptr_t)-4095L)
#define PTR_ERR(ptr) ((int)(intptr_t)(ptr))
#define ERR_PTR(err) ((void *)(intptr_t)(err))
#ifndef container_of
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
#endif
#define module_param(name, type, perm)
#define MODULE_PARM_DESC(name, desc)
#define dev_info(dev, fmt, ...) ((void)(dev))
#define dev_warn(dev, fmt, ...) ((void)(dev))
#define dev_err(dev, fmt, ...) ((void)(dev))
#define pr_info(fmt, ...) ((void)0)
#define LINUX_VERSION_CODE 0x070306
#define KERNEL_VERSION(a, b, c) (((a) << 16) + ((b) << 8) + (c))
typedef uint8_t u8;
typedef uint16_t u16;
typedef u64 dma_addr_t;
typedef int irqreturn_t;
#define IRQ_NONE        0
#define IRQ_HANDLED     1
#define IRQ_WAKE_THREAD 2
#define IRQF_SHARED     0x00000080UL
typedef irqreturn_t (*irq_handler_t)(int, void *);
typedef struct { int counter; } atomic_t;
static inline int atomic_read(const atomic_t *v) { return v->counter; }
static inline void atomic_set(atomic_t *v, int i) { v->counter = i; }
static inline void atomic_inc(atomic_t *v) { v->counter++; }
#include "platform_driver.h"
#include "rmapi_node.h"

struct kref { unsigned int count; };
static inline void kref_init(struct kref *k) { k->count = 1; }
static inline void kref_get(struct kref *k) { k->count++; }
static inline int kref_put(struct kref *k, void (*release)(struct kref *))
{
    if (k->count > 0 && --k->count == 0) {
        release(k);
        return 1;
    }
    return 0;
}

struct mutex { int locked; };
static inline void mutex_init(struct mutex *m) { m->locked = 0; }
static inline void mutex_lock(struct mutex *m) { m->locked = 1; }
static inline void mutex_unlock(struct mutex *m) { m->locked = 0; }

struct of_device_id { const char *compatible; };
struct resource { resource_size_t start; resource_size_t end; unsigned long flags; };
static inline resource_size_t resource_size(const struct resource *r)
{
    return (r && r->end >= r->start) ? (r->end - r->start + 1) : 0;
}
struct device {
    u64 dma_mask;
    bool pm_enabled;
    int pm_usage;
    void *pm_domain;
    void *mock_inst_cpu;
    dma_addr_t mock_inst_dma;
    void *mock_scratch_cpus[3];
    dma_addr_t mock_scratch_dmas[3];
    void *mock_blob_cpu;
    dma_addr_t mock_blob_dma;
    int mock_inst_allocs;
    int mock_inst_frees;
};
struct firmware {
    size_t size;
    const u8 *data;
};
static int nv_rs_mock_fw_fail_idx = -1;
static int nv_rs_mock_fw_held;
static const struct firmware *nv_rs_mock_fw_table[NV_RS_GV11B_FW_COUNT];
static const char *nv_rs_gv11b_fw_path(unsigned int idx);
static int request_firmware(const struct firmware **fw_out, const char *name, struct device *dev)
{
    unsigned int i;
    (void)dev;
    if (!fw_out || !name)
        return -EINVAL;
    for (i = 0; i < NV_RS_GV11B_FW_COUNT; i++) {
        const char *expected = nv_rs_gv11b_fw_path(i);
        if (expected && strcmp(name, expected) == 0) {
            if ((int)i == nv_rs_mock_fw_fail_idx || !nv_rs_mock_fw_table[i])
                return -ENOENT;
            *fw_out = nv_rs_mock_fw_table[i];
            nv_rs_mock_fw_held++;
            return 0;
        }
    }
    return -ENOENT;
}
static void release_firmware(const struct firmware *fw)
{
    if (fw && nv_rs_mock_fw_held > 0)
        nv_rs_mock_fw_held--;
}
static void *dma_alloc_coherent(struct device *dev, size_t size, dma_addr_t *dma_handle, int gfp)
{
    int live;

    (void)gfp;
    if (!dev || !dma_handle)
        return NULL;
    if (size == NV_RS_GV11B_WPR_BLOB_BYTES) {
        if (!dev->mock_blob_cpu)
            return NULL;
        *dma_handle = dev->mock_blob_dma;
        dev->mock_inst_allocs++;
        return dev->mock_blob_cpu;
    }
    if (size > NV_RS_GV11B_INST_BLOCK_BYTES)
        return NULL;
    live = dev->mock_inst_allocs - dev->mock_inst_frees;
    if (live == 0) {
        if (!dev->mock_inst_cpu)
            return NULL;
        *dma_handle = dev->mock_inst_dma;
        dev->mock_inst_allocs++;
        return dev->mock_inst_cpu;
    }
    if (live >= 1 && live <= 3 && dev->mock_scratch_cpus[live - 1]) {
        *dma_handle = dev->mock_scratch_dmas[live - 1];
        dev->mock_inst_allocs++;
        return dev->mock_scratch_cpus[live - 1];
    }
    return NULL;
}
static void dma_free_coherent(struct device *dev, size_t size, void *cpu_addr, dma_addr_t dma_handle)
{
    (void)size;
    (void)dma_handle;
    if (dev && cpu_addr && dev->mock_inst_frees < dev->mock_inst_allocs)
        dev->mock_inst_frees++;
}
#define wmb() ((void)0)
struct nv_rs_mock_irq_slot {
    bool active;
    int irq;
    irq_handler_t top;
    irq_handler_t thread;
    void *dev_id;
};
static struct nv_rs_mock_irq_slot nv_rs_mock_irqs[2];
static int request_threaded_irq(unsigned int irq, irq_handler_t handler, irq_handler_t thread_fn,
                                unsigned long flags, const char *name, void *dev)
{
    unsigned int idx;
    (void)flags;
    (void)name;
    for (idx = 0; idx < 2; idx++) {
        if (!nv_rs_mock_irqs[idx].active) {
            nv_rs_mock_irqs[idx].active = true;
            nv_rs_mock_irqs[idx].irq = (int)irq;
            nv_rs_mock_irqs[idx].top = handler;
            nv_rs_mock_irqs[idx].thread = thread_fn;
            nv_rs_mock_irqs[idx].dev_id = dev;
            return 0;
        }
    }
    return -ENOSPC;
}
static void free_irq(unsigned int irq, void *dev_id)
{
    unsigned int idx;
    for (idx = 0; idx < 2; idx++) {
        if (nv_rs_mock_irqs[idx].active &&
            nv_rs_mock_irqs[idx].irq == (int)irq &&
            nv_rs_mock_irqs[idx].dev_id == dev_id) {
            nv_rs_mock_irqs[idx].active = false;
            nv_rs_mock_irqs[idx].top = NULL;
            nv_rs_mock_irqs[idx].thread = NULL;
            nv_rs_mock_irqs[idx].dev_id = NULL;
        }
    }
}
static inline int nv_rs_mock_fire_irq(unsigned int idx)
{
    irqreturn_t rc;
    if (idx >= 2 || !nv_rs_mock_irqs[idx].active || !nv_rs_mock_irqs[idx].top)
        return -ENOENT;
    rc = nv_rs_mock_irqs[idx].top(nv_rs_mock_irqs[idx].irq, nv_rs_mock_irqs[idx].dev_id);
    if (rc == IRQ_WAKE_THREAD && nv_rs_mock_irqs[idx].thread)
        return nv_rs_mock_irqs[idx].thread(nv_rs_mock_irqs[idx].irq, nv_rs_mock_irqs[idx].dev_id);
    return rc;
}
static u32 nv_rs_mock_rd32_le(const u8 *p)
{
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}
static int nv_rs_gv11b_validate_acr(const u8 *b, size_t len, u32 *out_off, u32 *out_sz)
{
    u32 bin_sz, hdr_off, d_off, d_sz;
    if (!b || len < 24 || nv_rs_mock_rd32_le(b) != 0x10deU)
        return -EINVAL;
    if (nv_rs_mock_rd32_le(b + 4) != 1U)
        return -EINVAL;
    bin_sz = nv_rs_mock_rd32_le(b + 8);
    hdr_off = nv_rs_mock_rd32_le(b + 12);
    d_off = nv_rs_mock_rd32_le(b + 16);
    d_sz = nv_rs_mock_rd32_le(b + 20);
    if (bin_sz < 24 || bin_sz > len || hdr_off < 24 || hdr_off > d_off || d_sz == 0 || d_off + d_sz > bin_sz)
        return -EINVAL;
    if (out_off) *out_off = d_off;
    if (out_sz) *out_sz = d_sz;
    return 0;
}
static int nv_rs_gv11b_validate_falcon_desc(const u8 *b, size_t len, u32 *out_imem, u32 *out_entry)
{
    u32 start, sz, imem, entry;
    if (!b || len < 528)
        return -EINVAL;
    start = nv_rs_mock_rd32_le(b);
    sz = nv_rs_mock_rd32_le(b + 4);
    imem = nv_rs_mock_rd32_le(b + 8);
    entry = nv_rs_mock_rd32_le(b + 12);
    if (sz == 0 || (sz & 3U) != 0 || 16U + start + sz > len || entry < imem || entry >= imem + sz)
        return -EINVAL;
    if (out_imem) *out_imem = imem;
    if (out_entry) *out_entry = entry;
    return 0;
}
static int nv_rs_gv11b_validate_pmu_desc(const u8 *b, size_t len, size_t img_len, u32 *out_img_sz)
{
    u32 d_sz, img_sz;
    if (!b || len < 0x290)
        return -EINVAL;
    d_sz = nv_rs_mock_rd32_le(b);
    img_sz = nv_rs_mock_rd32_le(b + 4);
    if (d_sz != 0x290 || img_sz == 0 || img_len < img_sz || (img_len & 3U) != 0)
        return -EINVAL;
    if (out_img_sz) *out_img_sz = img_sz;
    return 0;
}
static int nv_rs_gv11b_validate_netlist(const u8 *b, size_t len, u32 *out_regions)
{
    u32 regions;
    if (!b || len < 8 || len > 256U * 1024U)
        return -EINVAL;
    regions = nv_rs_mock_rd32_le(b + 4);
    if (regions == 0 || regions > 64U)
        return -EINVAL;
    if (out_regions) *out_regions = regions;
    return 0;
}
static int nv_rs_gv11b_encode_bar2_bind(u64 dma_addr, u32 *out_reg)
{
    if (!out_reg || dma_addr == 0 || (dma_addr & 4095ULL) != 0 || (dma_addr >> 40) != 0)
        return -EINVAL;
    *out_reg = 0xc0000000U | (2U << 28) | (u32)(dma_addr >> 12);
    return 0;
}
struct clk { int enabled; unsigned long rate_hz; };
struct reset_control { int deasserted; };
struct platform_device {
    const char *name;
    struct device dev;
    struct resource res[2];
    int num_resources;
    int irqs[2];
    int num_irqs;
    void *drvdata;
    struct clk *clk_gpu;
    struct clk *clk_pwr;
    struct clk *clk_fuse;
    struct reset_control *rst_gpu;
    void *mmio_bar0;
    void *mmio_bar1;
    int fail_dma_bits_gt;
};
struct device_driver {
    const char *name;
    const struct of_device_id *of_match_table;
};
struct platform_driver {
    int (*probe)(struct platform_device *);
    void (*remove)(struct platform_device *);
    struct device_driver driver;
};

static void *nv_rs_mock_alloc(size_t sz);
static void nv_rs_mock_free(void *p);
#define kzalloc(sz, flags) ((void)(flags), nv_rs_mock_alloc(sz))
#define kfree(p) nv_rs_mock_free(p)
static inline void *platform_get_drvdata(const struct platform_device *pdev) { return pdev->drvdata; }
static inline void platform_set_drvdata(struct platform_device *pdev, void *d) { pdev->drvdata = d; }
static inline struct resource *platform_get_resource(struct platform_device *pdev,
                                                     unsigned int type, unsigned int num)
{
    if ((int)num >= pdev->num_resources)
        return NULL;
    if ((pdev->res[num].flags & type) != type)
        return NULL;
    return &pdev->res[num];
}
static inline void __iomem *devm_ioremap_resource(struct device *dev, const struct resource *r)
{
    struct platform_device *pdev = (struct platform_device *)((char *)dev - offsetof(struct platform_device, dev));
    if (!r)
        return ERR_PTR(-EINVAL);
    if (r == &pdev->res[0])
        return pdev->mmio_bar0 ? pdev->mmio_bar0 : ERR_PTR(-ENOMEM);
    if (r == &pdev->res[1])
        return pdev->mmio_bar1 ? pdev->mmio_bar1 : ERR_PTR(-ENOMEM);
    return ERR_PTR(-EINVAL);
}
static inline int dma_set_mask_and_coherent(struct device *dev, u64 mask)
{
    struct platform_device *pdev = (struct platform_device *)((char *)dev - offsetof(struct platform_device, dev));
    if (pdev->fail_dma_bits_gt > 0 && mask > DMA_BIT_MASK(pdev->fail_dma_bits_gt))
        return -EIO;
    dev->dma_mask = mask;
    return 0;
}
static inline struct clk *devm_clk_get_optional(struct device *dev, const char *id)
{
    struct platform_device *pdev = (struct platform_device *)((char *)dev - offsetof(struct platform_device, dev));
    if (!id)
        return NULL;
    if (id[0] == 'g') return pdev->clk_gpu;
    if (id[0] == 'p') return pdev->clk_pwr;
    if (id[0] == 'f') return pdev->clk_fuse;
    return NULL;
}
static inline int clk_prepare_enable(struct clk *c) { if (c) c->enabled++; return 0; }
static inline void clk_disable_unprepare(struct clk *c) { if (c && c->enabled > 0) c->enabled--; }
static inline unsigned long clk_get_rate(struct clk *c) { return c ? c->rate_hz : 0UL; }
static inline struct reset_control *devm_reset_control_get_optional(struct device *dev, const char *id)
{
    struct platform_device *pdev = (struct platform_device *)((char *)dev - offsetof(struct platform_device, dev));
    (void)id;
    return pdev->rst_gpu;
}
static inline int reset_control_deassert(struct reset_control *r) { if (r) r->deasserted = 1; return 0; }
static inline int reset_control_assert(struct reset_control *r) { if (r) r->deasserted = 0; return 0; }
static inline void pm_runtime_enable(struct device *dev) { dev->pm_enabled = true; }
static inline void pm_runtime_disable(struct device *dev) { dev->pm_enabled = false; }
static inline int pm_runtime_resume_and_get(struct device *dev) { dev->pm_usage++; return 0; }
static inline void pm_runtime_put_sync(struct device *dev) { if (dev->pm_usage > 0) dev->pm_usage--; }
static inline int platform_get_irq(struct platform_device *pdev, unsigned int num)
{
    if ((int)num >= pdev->num_irqs) return -ENXIO;
    return pdev->irqs[num];
}
static inline int platform_get_irq_optional(struct platform_device *pdev, unsigned int num)
{
    if ((int)num >= pdev->num_irqs) return -ENXIO;
    return pdev->irqs[num];
}
static inline u32 readl(const volatile void __iomem *addr)
{
    return *(const volatile u32 *)addr;
}
static inline void writel(u32 val, volatile void __iomem *addr)
{
    *(volatile u32 *)addr = val;
}
static int nv_rs_mock_plat_registered;
static inline int platform_driver_register(struct platform_driver *drv)
{
    (void)drv;
    nv_rs_mock_plat_registered++;
    return 0;
}
static inline void platform_driver_unregister(struct platform_driver *drv)
{
    (void)drv;
    if (nv_rs_mock_plat_registered > 0)
        nv_rs_mock_plat_registered--;
}
static int nv_rs_mock_rmapi_registered;
static int nv_rs_mock_rmapi_add_fail;
static int nv_rs_mock_rmapi_early_read_rc;
static u32 nv_rs_mock_rmapi_early_boot42;
static struct nv_rs_rmapi_gpu_desc nv_rs_mock_rmapi_desc;
static int (*nv_rs_mock_rmapi_read32)(void *cookie, u64 offset, u32 *value);
static void (*nv_rs_mock_rmapi_release)(void *cookie);
static void *nv_rs_mock_rmapi_cookie;
int nv_rs_rmapi_node_gpu_add_desc(const struct nv_rs_rmapi_gpu_desc *desc)
{
    if (!desc)
        return -EINVAL;
    if (nv_rs_mock_rmapi_add_fail < 0)
        return nv_rs_mock_rmapi_add_fail;
    nv_rs_mock_rmapi_desc = *desc;
    nv_rs_mock_rmapi_read32 = desc->read32;
    nv_rs_mock_rmapi_release = desc->release;
    nv_rs_mock_rmapi_cookie = desc->cookie;
    nv_rs_mock_rmapi_early_read_rc = -ENOENT;
    nv_rs_mock_rmapi_early_boot42 = 0U;
    if (desc->read32)
        nv_rs_mock_rmapi_early_read_rc =
            desc->read32(desc->cookie, 0xa00U, &nv_rs_mock_rmapi_early_boot42);
    nv_rs_mock_rmapi_registered++;
    return 0;
}
int nv_rs_rmapi_node_gpu_reader_by_bdf(u32 domain, u8 bus, u8 slot,
                                       int (*read32)(void *cookie, u64 offset, u32 *value),
                                       void (*release)(void *cookie), void *cookie)
{
    if (!nv_rs_mock_rmapi_registered || domain != NV_RS_PLAT_DOMAIN ||
        bus != NV_RS_PLAT_BUS || slot != NV_RS_PLAT_SLOT)
        return -ENOENT;
    nv_rs_mock_rmapi_read32 = read32;
    nv_rs_mock_rmapi_release = release;
    nv_rs_mock_rmapi_cookie = cookie;
    return 0;
}
void nv_rs_rmapi_node_gpu_remove_by_bdf(u32 domain, u8 bus, u8 slot)
{
    void (*rel)(void *) = nv_rs_mock_rmapi_release;
    void *cookie = nv_rs_mock_rmapi_cookie;
    if (domain != NV_RS_PLAT_DOMAIN || bus != NV_RS_PLAT_BUS || slot != NV_RS_PLAT_SLOT)
        return;
    nv_rs_mock_rmapi_read32 = NULL;
    nv_rs_mock_rmapi_release = NULL;
    nv_rs_mock_rmapi_cookie = NULL;
    if (nv_rs_mock_rmapi_registered > 0)
        nv_rs_mock_rmapi_registered--;
    if (rel)
        rel(cookie);
}
#define NV_RS_HWMON_VALID_POWER_CAP (1u << 4)
#define NV_RS_HWMON_VALID_GPC_CLK   (1u << 6)
struct nv_rs_hwmon_sample {
    u32 valid_mask;
    s32 temp_mc, temp_max_mc, temp_crit_mc;
    u64 power_uw, power_cap_uw;
    u32 volt_mv, gpc_mhz, mem_mhz, gpu_util_pct, mem_util_pct, pstate;
};
static int nv_rs_mock_hwmon_registered;
static int nv_rs_mock_hwmon_fail;
static u32 nv_rs_mock_hwmon_gpu_id;
static u32 nv_rs_mock_hwmon_cap_mw, nv_rs_mock_hwmon_tmax, nv_rs_mock_hwmon_tcrit;
static struct nv_rs_hwmon_sample nv_rs_mock_hwmon_sample;
static int nv_rs_hwmon_register_dev(struct device *dev, u32 gpu_id)
{
    (void)dev;
    if (nv_rs_mock_hwmon_fail < 0)
        return nv_rs_mock_hwmon_fail;
    nv_rs_mock_hwmon_registered++;
    nv_rs_mock_hwmon_gpu_id = gpu_id;
    return 0;
}
static void nv_rs_hwmon_unregister_dev(struct device *dev)
{
    (void)dev;
    if (nv_rs_mock_hwmon_registered > 0)
        nv_rs_mock_hwmon_registered--;
}
static void nv_rs_hwmon_set_limits(u32 gpu_id, u32 cap_mw, u32 tmax, u32 tcrit)
{
    if (gpu_id == nv_rs_mock_hwmon_gpu_id) {
        nv_rs_mock_hwmon_cap_mw = cap_mw;
        nv_rs_mock_hwmon_tmax = tmax;
        nv_rs_mock_hwmon_tcrit = tcrit;
    }
}
static void nv_rs_hwmon_update_sample(u32 gpu_id, const struct nv_rs_hwmon_sample *s)
{
    if (s && gpu_id == nv_rs_mock_hwmon_gpu_id)
        nv_rs_mock_hwmon_sample = *s;
}
static u8 nv_rs_mock_acr_scratch[64U * 1024U];
static bool nv_rs_mock_acr_in_use;
static int nv_rs_mock_kv_allocs;
static int nv_rs_mock_kv_frees;
static void *nv_rs_mock_kvzalloc(size_t sz)
{
    if (nv_rs_mock_acr_in_use || sz == 0 || sz > sizeof(nv_rs_mock_acr_scratch))
        return NULL;
    memset(nv_rs_mock_acr_scratch, 0, sz);
    nv_rs_mock_acr_in_use = true;
    nv_rs_mock_kv_allocs++;
    return nv_rs_mock_acr_scratch;
}
static void nv_rs_mock_kvfree(void *p)
{
    if (p == nv_rs_mock_acr_scratch && nv_rs_mock_acr_in_use) {
        nv_rs_mock_acr_in_use = false;
        nv_rs_mock_kv_frees++;
    }
}
#define kvzalloc(sz, flags) ((void)(flags), nv_rs_mock_kvzalloc(sz))
#define kvfree(p) nv_rs_mock_kvfree(p)
static inline void udelay(unsigned int us) { (void)us; }

static int nv_rs_gv11b_dvfs_hwmon_sample(u32 gpc_khz, u32 power_cap_mw,
                                         u32 *out_gpc_mhz, u64 *out_cap_uw,
                                         s32 *out_tmax_mc, s32 *out_tcrit_mc,
                                         u32 *out_valid_mask)
{
    u32 mask = (1u << 1) | (1u << 2) | (1u << 4);
    u32 cap_mw = power_cap_mw;
    u32 mhz = (gpc_khz > 0U) ? (gpc_khz / 1000U) : 0U;

    if (cap_mw < 10000U) cap_mw = 10000U;
    if (cap_mw > 30000U) cap_mw = 30000U;
    if (mhz > 0U) mask |= (1u << 6);
    if (out_gpc_mhz) *out_gpc_mhz = mhz;
    if (out_cap_uw) *out_cap_uw = (u64)cap_mw * 1000ULL;
    if (out_tmax_mc) *out_tmax_mc = 95000;
    if (out_tcrit_mc) *out_tcrit_mc = 105000;
    if (out_valid_mask) *out_valid_mask = mask;
    return 0;
}
static bool nv_rs_mock_privring_timeout;
static u32 nv_rs_mock_wpr_info_lo;
static u32 nv_rs_mock_wpr_info_hi;
static int nv_rs_gv11b_fb_bringup(void *ctx,
                                  int (*read_fn)(void *, u32, u32 *),
                                  int (*write_fn)(void *, u32, u32),
                                  u64 flush_dma, u64 debug_wr_dma, u64 debug_rd_dma,
                                  u8 coherent, u8 priv_sec_en)
{
    u32 ctrl = 0, ap = coherent ? 2U : 3U;
    int rc;

    if (!read_fn || !write_fn) return -EINVAL;
    if ((flush_dma >> 40) || (flush_dma & 255ULL)) return -EINVAL;
    if ((debug_wr_dma >> 40) || (debug_wr_dma & 4095ULL)) return -EINVAL;
    if ((debug_rd_dma >> 40) || (debug_rd_dma & 4095ULL)) return -EINVAL;
    if ((rc = write_fn(ctx, 0x12004cU, 4U)) < 0) return rc;
    if (!nv_rs_mock_privring_timeout) {
        if ((rc = write_fn(ctx, 0x12004cU, 0U)) < 0) return rc;
    }
    if ((rc = read_fn(ctx, 0x12004cU, &ctrl)) < 0) return rc;
    if (ctrl != 0U) return -ETIMEDOUT;
    if ((rc = write_fn(ctx, 0x100c10U, (u32)(flush_dma >> 8))) < 0) return rc;
    if ((rc = write_fn(ctx, 0x100cc8U, (u32)(debug_wr_dma >> 8) | ap)) < 0) return rc;
    if ((rc = write_fn(ctx, 0x100cccU, (u32)(debug_rd_dma >> 8) | ap)) < 0) return rc;
    if (!priv_sec_en) {
        if ((rc = write_fn(ctx, 0x100ce4U, 0xffffffffU)) < 0) return rc;
    }
    return 0;
}
static int nv_rs_gv11b_mmu_invalidate_pdb(void *ctx,
                                          int (*read_fn)(void *, u32, u32 *),
                                          int (*write_fn)(void *, u32, u32),
                                          u64 pdb_dma, u8 coherent)
{
    u32 ctrl = 0;
    int rc;

    (void)coherent;
    if (!read_fn || !write_fn || (pdb_dma >> 40) || (pdb_dma & 4095ULL)) return -EINVAL;
    if ((rc = read_fn(ctx, 0x100c80U, &ctrl)) < 0) return rc;
    if ((ctrl & 0x00ff0000U) == 0U) return -ETIMEDOUT;
    if ((rc = write_fn(ctx, 0x100cb8U, (u32)((pdb_dma >> 12) << 4) | 2U)) < 0) return rc;
    if ((rc = write_fn(ctx, 0x100cbcU, 0x80000001U)) < 0) return rc;
    if ((rc = read_fn(ctx, 0x100c80U, &ctrl)) < 0) return rc;
    if ((ctrl & 0x8000U) == 0U) return -ETIMEDOUT;
    return 0;
}
static int nv_rs_gv11b_acr_probe(void *ctx,
                                 int (*read_fn)(void *, u32, u32 *),
                                 int (*write_fn)(void *, u32, u32),
                                 u8 *out_priv_sec, u8 *out_sec_debug,
                                 u64 *out_wpr_start, u64 *out_wpr_end)
{
    u32 priv_sec = 0, sec_dbg = 0, scp = 0, lo = 0, hi = 0;
    u64 start = 0, end = 0;
    int rc;

    if (!read_fn || !write_fn) return -EINVAL;
    if ((rc = read_fn(ctx, 0x021434U, &priv_sec)) < 0) return rc;
    if ((rc = read_fn(ctx, 0x021218U, &sec_dbg)) < 0) return rc;
    if ((rc = read_fn(ctx, 0x10ac08U, &scp)) < 0) return rc;
    (void)scp;
    if ((rc = write_fn(ctx, 0x100cd4U, 2U)) < 0) return rc;
    if ((rc = read_fn(ctx, 0x100cd4U, &lo)) < 0) return rc;
    if (nv_rs_mock_wpr_info_lo != 0U) lo = nv_rs_mock_wpr_info_lo;
    if ((rc = write_fn(ctx, 0x100cd4U, 3U)) < 0) return rc;
    if ((rc = read_fn(ctx, 0x100cd4U, &hi)) < 0) return rc;
    if (nv_rs_mock_wpr_info_hi != 0U) hi = nv_rs_mock_wpr_info_hi;
    if ((lo & 0xfU) == 2U && (hi & 0xfU) == 3U) {
        start = ((u64)(lo & ~0xfU)) << 8;
        end = (((u64)(hi & ~0xfU)) << 8) + 0x20000ULL;
        if (start == 0ULL || start >= end || end > (1ULL << 40) ||
            ((start | end) & ((128ULL * 1024ULL) - 1ULL)) != 0ULL) {
            start = 0ULL;
            end = 0ULL;
        }
    }
    if (out_priv_sec) *out_priv_sec = priv_sec ? 1U : 0U;
    if (out_sec_debug) *out_sec_debug = sec_dbg ? 1U : 0U;
    if (out_wpr_start) *out_wpr_start = start;
    if (out_wpr_end) *out_wpr_end = end;
    return 0;
}
static int nv_rs_gv11b_compose_wpr_blob(const u8 *fecs, size_t fecs_len,
                                        const u8 *fecs_sig, size_t fecs_sig_len,
                                        const u8 *gpccs, size_t gpccs_len,
                                        const u8 *gpccs_sig, size_t gpccs_sig_len,
                                        const u8 *netlist, size_t netlist_len,
                                        u64 wpr_start, u64 wpr_end,
                                        u8 *out_blob, size_t out_cap,
                                        u32 *out_blob_size)
{
    if (!fecs || fecs_len < 528U || !fecs_sig || fecs_sig_len != 108U ||
        !gpccs || gpccs_len < 528U || !gpccs_sig || gpccs_sig_len != 108U ||
        !netlist || netlist_len < 8U || !out_blob || out_cap < 0x2000U ||
        !out_blob_size || wpr_start == 0ULL || wpr_start >= wpr_end)
        return -EINVAL;
    if (nv_rs_mock_rd32_le(netlist + 4) < 4U)
        return -EINVAL;
    memset(out_blob, 0, 0x2000U);
    out_blob[0] = 3U;
    out_blob[24] = 2U;
    *out_blob_size = 0x2000U;
    return 0;
}
static int nv_rs_gv11b_acr_run_pmu(void *ctx,
                                   int (*read_fn)(void *, u32, u32 *),
                                   int (*write_fn)(void *, u32, u32),
                                   void (*delay_fn)(u32),
                                   u8 *acr_mut, size_t acr_len,
                                   u64 wpr_start, u64 wpr_end,
                                   u64 inst_dma, u64 blob_dma, u32 blob_size,
                                   u8 coherent, u8 use_dbg,
                                   u32 *out_mailbox0, u32 *out_mailbox1,
                                   u32 *out_bar0_err, u32 *out_ecc)
{
    u32 mb0 = 0, ecc = 0;
    int rc;

    (void)coherent;
    (void)use_dbg;
    if (!read_fn || !write_fn || !delay_fn || !acr_mut || acr_len < 24U) return -EINVAL;
    if (wpr_start == 0ULL || wpr_start >= wpr_end || (inst_dma & 255ULL)) return -EINVAL;
    if (blob_dma == 0ULL || blob_size == 0U || (blob_dma >> 40)) return -EINVAL;
    delay_fn(1U);
    if ((rc = read_fn(ctx, 0x10a040U, &mb0)) < 0) return rc;
    if ((rc = read_fn(ctx, 0x10a6b0U, &ecc)) < 0) return rc;
    if (out_mailbox0) *out_mailbox0 = mb0;
    if (out_mailbox1) *out_mailbox1 = 0U;
    if (out_bar0_err) *out_bar0_err = 0U;
    if (out_ecc) *out_ecc = ecc;
    return (mb0 == 0U && (ecc & 0x300U) == 0U) ? 0 : -EIO;
}
static int nv_rs_gv11b_gr_bringup(void *ctx,
                                  int (*read_fn)(void *, u32, u32 *),
                                  int (*write_fn)(void *, u32, u32),
                                  void (*delay_fn)(u32),
                                  u8 do_fecs_start, u8 do_ecc_scrub, u32 tpc_mask,
                                  u32 *out_image_size, u8 *out_ecc_enabled,
                                  u32 *out_ecc_status)
{
    u32 fecs_mb = 0, ecc_fuse = 0;
    int rc;

    (void)delay_fn;
    (void)do_ecc_scrub;
    (void)tpc_mask;
    if (!read_fn || !write_fn) return -EINVAL;
    if ((rc = write_fn(ctx, 0x409c24U, 0x007f0003U)) < 0) return rc;
    if (do_fecs_start) {
        if ((rc = read_fn(ctx, 0x409800U, &fecs_mb)) < 0) return rc;
    }
    if ((rc = read_fn(ctx, 0x021228U, &ecc_fuse)) < 0) return rc;
    if (out_image_size) *out_image_size = do_fecs_start ? fecs_mb : 0U;
    if (out_ecc_enabled) *out_ecc_enabled = ecc_fuse ? 1U : 0U;
    if (out_ecc_status) {
        for (int i = 0; i < 8; i++)
            out_ecc_status[i] = 0U;
    }
    return 0;
}
#else
#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/version.h>
#include "hwmon_adapter.h"
#include "platform_driver.h"
#include "rmapi_node.h"

extern int nv_rs_gv11b_validate_acr(const u8 *bytes, size_t len, u32 *out_data_offset, u32 *out_data_size);
extern int nv_rs_gv11b_validate_falcon_desc(const u8 *bytes, size_t len, u32 *out_imem_offset, u32 *out_entry);
extern int nv_rs_gv11b_validate_pmu_desc(const u8 *bytes, size_t len, size_t image_len, u32 *out_image_size);
extern int nv_rs_gv11b_validate_netlist(const u8 *bytes, size_t len, u32 *out_regions);
extern int nv_rs_gv11b_encode_bar2_bind(u64 inst_dma, u32 *out_reg);
extern int nv_rs_gv11b_dvfs_hwmon_sample(u32 gpc_khz, u32 power_cap_mw,
                                         u32 *out_gpc_mhz, u64 *out_cap_uw,
                                         s32 *out_tmax_mc, s32 *out_tcrit_mc,
                                         u32 *out_valid_mask);
extern int nv_rs_gv11b_fb_bringup(void *ctx,
                                  int (*read_fn)(void *, u32, u32 *),
                                  int (*write_fn)(void *, u32, u32),
                                  u64 flush_dma, u64 debug_wr_dma, u64 debug_rd_dma,
                                  u8 coherent, u8 priv_sec_en);
extern int nv_rs_gv11b_mmu_invalidate_pdb(void *ctx,
                                          int (*read_fn)(void *, u32, u32 *),
                                          int (*write_fn)(void *, u32, u32),
                                          u64 pdb_dma, u8 coherent);
extern int nv_rs_gv11b_acr_probe(void *ctx,
                                 int (*read_fn)(void *, u32, u32 *),
                                 int (*write_fn)(void *, u32, u32),
                                 u8 *out_priv_sec, u8 *out_sec_debug,
                                 u64 *out_wpr_start, u64 *out_wpr_end);
extern int nv_rs_gv11b_compose_wpr_blob(const u8 *fecs, size_t fecs_len,
                                        const u8 *fecs_sig, size_t fecs_sig_len,
                                        const u8 *gpccs, size_t gpccs_len,
                                        const u8 *gpccs_sig, size_t gpccs_sig_len,
                                        const u8 *netlist, size_t netlist_len,
                                        u64 wpr_start, u64 wpr_end,
                                        u8 *out_blob, size_t out_cap,
                                        u32 *out_blob_size);
extern int nv_rs_gv11b_acr_run_pmu(void *ctx,
                                   int (*read_fn)(void *, u32, u32 *),
                                   int (*write_fn)(void *, u32, u32),
                                   void (*delay_fn)(u32),
                                   u8 *acr_mut, size_t acr_len,
                                   u64 wpr_start, u64 wpr_end,
                                   u64 inst_dma, u64 blob_dma, u32 blob_size,
                                   u8 coherent, u8 use_dbg,
                                   u32 *out_mailbox0, u32 *out_mailbox1,
                                   u32 *out_bar0_err, u32 *out_ecc);
extern int nv_rs_gv11b_gr_bringup(void *ctx,
                                  int (*read_fn)(void *, u32, u32 *),
                                  int (*write_fn)(void *, u32, u32),
                                  void (*delay_fn)(u32),
                                  u8 do_fecs_start, u8 do_ecc_scrub, u32 tpc_mask,
                                  u32 *out_image_size, u8 *out_ecc_enabled,
                                  u32 *out_ecc_status);

MODULE_FIRMWARE("gv11b/acr_ucode_prod.bin");
MODULE_FIRMWARE("gv11b/pmu_bl.bin");
MODULE_FIRMWARE("gv11b/pmu_sig.bin");
MODULE_FIRMWARE("gv11b/gpmu_ucode_desc.bin");
MODULE_FIRMWARE("gv11b/gpmu_ucode_image.bin");
MODULE_FIRMWARE("gv11b/fecs.bin");
MODULE_FIRMWARE("gv11b/fecs_sig.bin");
MODULE_FIRMWARE("gv11b/gpccs.bin");
MODULE_FIRMWARE("gv11b/gpccs_sig.bin");
MODULE_FIRMWARE("gv11b/NETA_img.bin");
#endif

static const char *nv_rs_gv11b_fw_path(unsigned int idx)
{
    static const char *const paths[NV_RS_GV11B_FW_COUNT] = {
        "gv11b/acr_ucode_prod.bin",
        "gv11b/pmu_bl.bin",
        "gv11b/pmu_sig.bin",
        "gv11b/gpmu_ucode_desc.bin",
        "gv11b/gpmu_ucode_image.bin",
        "gv11b/fecs.bin",
        "gv11b/fecs_sig.bin",
        "gv11b/gpccs.bin",
        "gv11b/gpccs_sig.bin",
        "gv11b/NETA_img.bin",
    };

    return (idx < NV_RS_GV11B_FW_COUNT) ? paths[idx] : NULL;
}

#define NV_RS_PMC_BOOT_0_OFF   0x0U
#define NV_RS_PMC_BOOT_42_OFF  0xa00U
#define NV_RS_PLAT_MIN_BAR0    0xa04U
#define NV_RS_GV11B_SIG_BYTES  108U
#define NV_RS_GV11B_PMU_BL_MAX (64U * 1024U)

static bool tegra_gv11b = false;
module_param(tegra_gv11b, bool, 0400);
MODULE_PARM_DESC(tegra_gv11b,
                 "Opt-in Tegra194 internal GV11B (nvidia,gv11b) platform device binding (default: 0)");

static unsigned int tegra_gv11b_bringup = 0;
module_param(tegra_gv11b_bringup, uint, 0400);
MODULE_PARM_DESC(tegra_gv11b_bringup,
                 "Tegra194 GV11B bring-up stage (0=probe+rmapi+hwmon, 1=+fw+bar2_inst+irq, 2=+bar2_bind, 3=+fb_privring_mmu+acr_probe, 4=+pmu_hs_acr, 5=+gr_deltas_ecc; default: 0)");

struct nv_rs_platform_gpu {
    struct kref refcount;
    struct platform_device *pdev;
    void __iomem *bar0;
    resource_size_t bar0_phys;
    resource_size_t bar0_len;
    void __iomem *bar1;
    resource_size_t bar1_phys;
    resource_size_t bar1_len;
    struct clk *clk_gpu;
    struct clk *clk_pwr;
    struct clk *clk_fuse;
    struct reset_control *rst_gpu;
    int irq_stall;
    int irq_nonstall;
    unsigned int dma_bits;
    u32 boot0;
    u32 boot42;
    struct mutex access;
    const struct firmware *fw_blobs[NV_RS_GV11B_FW_COUNT];
    bool fw_loaded;
    void *inst_cpu;
    dma_addr_t inst_dma;
    u32 bar2_block_reg;
    bool bar2_bound;
    void *fb_flush_cpu;
    dma_addr_t fb_flush_dma;
    void *fb_debug_wr_cpu;
    dma_addr_t fb_debug_wr_dma;
    void *fb_debug_rd_cpu;
    dma_addr_t fb_debug_rd_dma;
    bool fb_ready;
    u8 priv_sec_en;
    u8 sec_debug_en;
    u64 wpr1_start;
    u64 wpr1_end;
    void *acr_blob_cpu;
    dma_addr_t acr_blob_dma;
    u32 acr_blob_size;
    bool acr_ran;
    u32 acr_mailbox0;
    u32 acr_mailbox1;
    u32 acr_bar0_err;
    u32 acr_ecc_status;
    bool gr_ready;
    u8 gr_ecc_enabled;
    u32 gr_image_size;
    u32 gr_ecc_status[8];
    bool irq_stall_registered;
    bool irq_nonstall_registered;
    atomic_t irq_events;
    bool pm_active;
    bool clk_gpu_on;
    bool clk_pwr_on;
    bool clk_fuse_on;
    bool reset_deasserted;
    bool rmapi_registered;
    bool hwmon_registered;
    bool removed;
};

#ifdef NV_RS_PLATFORM_HOST_FIXTURE
static struct nv_rs_platform_gpu nv_rs_mock_gpu_slot;
static bool nv_rs_mock_gpu_in_use;
static void *nv_rs_mock_alloc(size_t sz)
{
    unsigned char *p = (unsigned char *)&nv_rs_mock_gpu_slot;
    size_t i;

    if (nv_rs_mock_gpu_in_use || sz > sizeof(nv_rs_mock_gpu_slot))
        return NULL;
    for (i = 0; i < sizeof(nv_rs_mock_gpu_slot); i++)
        p[i] = 0;
    nv_rs_mock_gpu_in_use = true;
    return &nv_rs_mock_gpu_slot;
}
static void nv_rs_mock_free(void *p)
{
    if (p == &nv_rs_mock_gpu_slot)
        nv_rs_mock_gpu_in_use = false;
}
#endif

static bool platform_driver_registered;

static void nv_rs_platform_free(struct kref *ref)
{
    struct nv_rs_platform_gpu *g = container_of(ref, struct nv_rs_platform_gpu, refcount);
    kfree(g);
}

static int nv_rs_platform_rmapi_read32(void *cookie, u64 offset, u32 *value)
{
    return nv_rs_platform_read32((struct nv_rs_platform_gpu *)cookie, offset, value);
}

static void nv_rs_platform_rmapi_release(void *cookie)
{
    struct nv_rs_platform_gpu *g = (struct nv_rs_platform_gpu *)cookie;
    if (g)
        kref_put(&g->refcount, nv_rs_platform_free);
}

static void nv_rs_platform_quiesce(struct nv_rs_platform_gpu *g)
{
    struct device *dev;

    if (!g || !g->pdev)
        return;
    dev = &g->pdev->dev;

    nv_rs_platform_irq_unregister(g);
    nv_rs_platform_free_acr_blob(g);
    nv_rs_platform_free_fb_scratch(g);
    nv_rs_platform_free_inst_block(g);
    nv_rs_platform_release_gv11b_fw(g);

    if (g->reset_deasserted && g->rst_gpu) {
        reset_control_assert(g->rst_gpu);
        g->reset_deasserted = false;
    }
    if (g->clk_fuse_on) {
        clk_disable_unprepare(g->clk_fuse);
        g->clk_fuse_on = false;
    }
    if (g->clk_pwr_on) {
        clk_disable_unprepare(g->clk_pwr);
        g->clk_pwr_on = false;
    }
    if (g->clk_gpu_on) {
        clk_disable_unprepare(g->clk_gpu);
        g->clk_gpu_on = false;
    }
    if (g->pm_active) {
        pm_runtime_put_sync(dev);
        pm_runtime_disable(dev);
        g->pm_active = false;
    }
}

void nv_rs_platform_release_gv11b_fw(struct nv_rs_platform_gpu *g)
{
    unsigned int i;

    if (!g)
        return;
    for (i = 0; i < NV_RS_GV11B_FW_COUNT; i++) {
        if (g->fw_blobs[i]) {
            release_firmware(g->fw_blobs[i]);
            g->fw_blobs[i] = NULL;
        }
    }
    g->fw_loaded = false;
}

int nv_rs_platform_load_gv11b_fw(struct nv_rs_platform_gpu *g)
{
    u32 tmp_a = 0, tmp_b = 0;
    unsigned int i;
    int err;

    if (!g || !g->pdev)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    if (g->fw_loaded)
        return 0;

    for (i = 0; i < NV_RS_GV11B_FW_COUNT; i++) {
        const char *fw_path = nv_rs_gv11b_fw_path(i);

        if (!fw_path) {
            nv_rs_platform_release_gv11b_fw(g);
            return -EINVAL;
        }
        err = request_firmware(&g->fw_blobs[i], fw_path, &g->pdev->dev);
        if (err < 0 || !g->fw_blobs[i]) {
            nv_rs_platform_release_gv11b_fw(g);
            return err < 0 ? err : -ENOENT;
        }
    }

    if (nv_rs_gv11b_validate_acr(g->fw_blobs[0]->data, g->fw_blobs[0]->size,
                                 &tmp_a, &tmp_b) != 0)
        goto fail_val;
    if (g->fw_blobs[1]->size > NV_RS_GV11B_PMU_BL_MAX ||
        nv_rs_gv11b_validate_acr(g->fw_blobs[1]->data, g->fw_blobs[1]->size,
                                 &tmp_a, &tmp_b) != 0 ||
        (tmp_b & 3U) != 0)
        goto fail_val;
    if (g->fw_blobs[2]->size != NV_RS_GV11B_SIG_BYTES ||
        g->fw_blobs[6]->size != NV_RS_GV11B_SIG_BYTES ||
        g->fw_blobs[8]->size != NV_RS_GV11B_SIG_BYTES)
        goto fail_val;
    if (nv_rs_gv11b_validate_pmu_desc(g->fw_blobs[3]->data, g->fw_blobs[3]->size,
                                      g->fw_blobs[4]->size, &tmp_a) != 0)
        goto fail_val;
    if (nv_rs_gv11b_validate_falcon_desc(g->fw_blobs[5]->data, g->fw_blobs[5]->size,
                                         &tmp_a, &tmp_b) != 0)
        goto fail_val;
    if (nv_rs_gv11b_validate_falcon_desc(g->fw_blobs[7]->data, g->fw_blobs[7]->size,
                                         &tmp_a, &tmp_b) != 0)
        goto fail_val;
    if (nv_rs_gv11b_validate_netlist(g->fw_blobs[9]->data, g->fw_blobs[9]->size,
                                     &tmp_a) != 0)
        goto fail_val;

    g->fw_loaded = true;
    return 0;

fail_val:
    nv_rs_platform_release_gv11b_fw(g);
    return -EINVAL;
}

void nv_rs_platform_free_inst_block(struct nv_rs_platform_gpu *g)
{
    if (!g || !g->pdev)
        return;
    if (g->inst_cpu) {
        dma_free_coherent(&g->pdev->dev, NV_RS_GV11B_INST_BLOCK_BYTES,
                          g->inst_cpu, g->inst_dma);
        g->inst_cpu = NULL;
    }
    g->inst_dma = 0;
    g->bar2_block_reg = 0;
    g->bar2_bound = false;
}

int nv_rs_platform_alloc_inst_block(struct nv_rs_platform_gpu *g, u64 *dma_out, u32 *bar2_reg_out)
{
    int err;

    if (!g || !g->pdev)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    if (!g->inst_cpu) {
        void *cpu;
        dma_addr_t dma = 0;
        u32 reg = 0;

        cpu = dma_alloc_coherent(&g->pdev->dev, NV_RS_GV11B_INST_BLOCK_BYTES,
                                 &dma, GFP_KERNEL);
        if (!cpu)
            return -ENOMEM;
        memset(cpu, 0, NV_RS_GV11B_INST_BLOCK_BYTES);
        err = nv_rs_gv11b_encode_bar2_bind((u64)dma, &reg);
        if (err < 0) {
            dma_free_coherent(&g->pdev->dev, NV_RS_GV11B_INST_BLOCK_BYTES, cpu, dma);
            return err;
        }
        g->inst_cpu = cpu;
        g->inst_dma = dma;
        g->bar2_block_reg = reg;
    }
    if (dma_out)
        *dma_out = (u64)g->inst_dma;
    if (bar2_reg_out)
        *bar2_reg_out = g->bar2_block_reg;
    return 0;
}

int nv_rs_platform_bind_bar2(struct nv_rs_platform_gpu *g)
{
    u32 readback = 0;
    int err;

    if (!g || !g->pdev || !g->bar2_block_reg)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    err = nv_rs_platform_write32(g, NV_RS_PBUS_BAR2_BLOCK_OFF, g->bar2_block_reg);
    if (err < 0)
        return err;
    err = nv_rs_platform_read32(g, NV_RS_PBUS_BAR2_BLOCK_OFF, &readback);
    if (err < 0)
        return err;
    if ((readback & 0x7fffffffU) != (g->bar2_block_reg & 0x7fffffffU)) {
        dev_err(&g->pdev->dev,
                "nvidia_rs: GV11B BAR2 bind mismatch wrote=0x%08x read=0x%08x\n",
                g->bar2_block_reg, readback);
        return -EIO;
    }
    g->bar2_bound = true;
    return 0;
}

/* Platform IRQ top-half: reads NV_PMC_INTR_{0,1} and masks EN_CLEAR without touching PCIe XVE. */
static irqreturn_t nv_rs_platform_irq_top(int irq, void *cookie)
{
    struct nv_rs_platform_gpu *g = (struct nv_rs_platform_gpu *)cookie;
    u32 intr_off, clear_off, pending;

    if (!g || READ_ONCE(g->removed) || !g->bar0)
        return IRQ_NONE;
    if (g->bar0_len < NV_RS_PMC_INTR_EN_CLEAR_1 + 4U)
        return IRQ_NONE;
    if (irq == g->irq_nonstall && g->irq_nonstall > 0) {
        intr_off = NV_RS_PMC_INTR_1_OFF;
        clear_off = NV_RS_PMC_INTR_EN_CLEAR_1;
    } else {
        intr_off = NV_RS_PMC_INTR_0_OFF;
        clear_off = NV_RS_PMC_INTR_EN_CLEAR_0;
    }
    pending = readl((const volatile char __iomem *)g->bar0 + intr_off);
    if (!pending)
        return IRQ_NONE;
    writel(pending, (volatile char __iomem *)g->bar0 + clear_off);
    atomic_inc(&g->irq_events);
    return IRQ_WAKE_THREAD;
}

static irqreturn_t nv_rs_platform_irq_thread(int irq, void *cookie)
{
    (void)irq;
    (void)cookie;
    return IRQ_HANDLED;
}

void nv_rs_platform_irq_unregister(struct nv_rs_platform_gpu *g)
{
    if (!g)
        return;
    if (g->bar0 && g->bar0_len >= NV_RS_PMC_INTR_EN_CLEAR_1 + 4U) {
        writel(0xffffffffU, (volatile char __iomem *)g->bar0 + NV_RS_PMC_INTR_EN_CLEAR_0);
        writel(0xffffffffU, (volatile char __iomem *)g->bar0 + NV_RS_PMC_INTR_EN_CLEAR_1);
    }
    if (g->irq_nonstall_registered && g->irq_nonstall > 0) {
        free_irq((unsigned int)g->irq_nonstall, g);
        g->irq_nonstall_registered = false;
    }
    if (g->irq_stall_registered && g->irq_stall > 0) {
        free_irq((unsigned int)g->irq_stall, g);
        g->irq_stall_registered = false;
    }
}

int nv_rs_platform_irq_register(struct nv_rs_platform_gpu *g)
{
    int err;

    if (!g || !g->pdev)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    if (g->irq_stall <= 0)
        return -ENXIO;
    if (!g->irq_stall_registered) {
        err = request_threaded_irq((unsigned int)g->irq_stall,
                                   nv_rs_platform_irq_top,
                                   nv_rs_platform_irq_thread,
                                   IRQF_SHARED,
                                   "nvidia_rs_gv11b_stall",
                                   g);
        if (err < 0)
            return err;
        g->irq_stall_registered = true;
    }
    if (g->irq_nonstall > 0 && !g->irq_nonstall_registered) {
        err = request_threaded_irq((unsigned int)g->irq_nonstall,
                                   nv_rs_platform_irq_top,
                                   nv_rs_platform_irq_thread,
                                   IRQF_SHARED,
                                   "nvidia_rs_gv11b_nonstall",
                                   g);
        if (err < 0) {
            nv_rs_platform_irq_unregister(g);
            return err;
        }
        g->irq_nonstall_registered = true;
    }
    return 0;
}

unsigned long nv_rs_platform_irq_count(const struct nv_rs_platform_gpu *g)
{
    return g ? (unsigned long)atomic_read(&g->irq_events) : 0UL;
}

bool nv_rs_platform_is_removed(struct nv_rs_platform_gpu *g)
{
    return !g || READ_ONCE(g->removed);
}

int nv_rs_platform_read32(struct nv_rs_platform_gpu *g, u64 offset, u32 *value)
{
    int err = 0;

    if (!g || !value)
        return -EINVAL;
    if ((offset & 3ULL) != 0)
        return -EINVAL;
    if (g->bar0_len < 4 || offset > (u64)(g->bar0_len - 4))
        return -ERANGE;

    mutex_lock(&g->access);
    if (nv_rs_platform_is_removed(g))
        err = -ENODEV;
    else
        *value = readl((const volatile char __iomem *)g->bar0 + offset);
    mutex_unlock(&g->access);
    return err;
}

int nv_rs_platform_write32(struct nv_rs_platform_gpu *g, u64 offset, u32 value)
{
    int err = 0;

    if (!g)
        return -EINVAL;
    if ((offset & 3ULL) != 0)
        return -EINVAL;
    if (g->bar0_len < 4 || offset > (u64)(g->bar0_len - 4))
        return -ERANGE;

    mutex_lock(&g->access);
    if (nv_rs_platform_is_removed(g))
        err = -ENODEV;
    else
        writel(value, (volatile char __iomem *)g->bar0 + offset);
    mutex_unlock(&g->access);
    return err;
}

int nv_rs_platform_bar0_info(struct nv_rs_platform_gpu *g, u64 *physical, u64 *bytes)
{
    if (!g || !physical || !bytes)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    *physical = (u64)g->bar0_phys;
    *bytes = (u64)g->bar0_len;
    return 0;
}

u32 nv_rs_platform_boot0(const struct nv_rs_platform_gpu *g)
{
    return g ? g->boot0 : 0U;
}

u32 nv_rs_platform_boot42(const struct nv_rs_platform_gpu *g)
{
    return g ? g->boot42 : 0U;
}

int nv_rs_platform_irq_stall(const struct nv_rs_platform_gpu *g)
{
    return g ? g->irq_stall : -ENODEV;
}

int nv_rs_platform_irq_nonstall(const struct nv_rs_platform_gpu *g)
{
    return g ? g->irq_nonstall : -ENODEV;
}

unsigned int nv_rs_platform_dma_bits(const struct nv_rs_platform_gpu *g)
{
    return g ? g->dma_bits : 0U;
}

static void nv_rs_platform_hwmon_init(struct nv_rs_platform_gpu *g)
{
    struct device *dev = &g->pdev->dev;
    unsigned long rate = g->clk_gpu ? clk_get_rate(g->clk_gpu) : 0UL;
    u32 gpc_khz = (rate >= 1000000UL) ? (u32)(rate / 1000UL) : 0U;
    u32 gpc_mhz = 0U, valid_mask = 0U;
    u64 cap_uw = 15000000ULL;
    s32 tmax_mc = 95000, tcrit_mc = 105000;
    struct nv_rs_hwmon_sample sample;

    if (nv_rs_hwmon_register_dev(dev, NV_RS_PLAT_GPU_ID) != 0)
        return;
    g->hwmon_registered = true;
    (void)nv_rs_gv11b_dvfs_hwmon_sample(gpc_khz, 15000U, &gpc_mhz, &cap_uw,
                                        &tmax_mc, &tcrit_mc, &valid_mask);
    nv_rs_hwmon_set_limits(NV_RS_PLAT_GPU_ID, 15000U,
                           (u32)(tmax_mc / 1000), (u32)(tcrit_mc / 1000));
    memset(&sample, 0, sizeof(sample));
    sample.valid_mask = valid_mask & (NV_RS_HWMON_VALID_POWER_CAP | NV_RS_HWMON_VALID_GPC_CLK);
    if (!sample.valid_mask)
        sample.valid_mask = NV_RS_HWMON_VALID_POWER_CAP;
    sample.power_cap_uw = cap_uw;
    sample.gpc_mhz = gpc_mhz;
    nv_rs_hwmon_update_sample(NV_RS_PLAT_GPU_ID, &sample);
}

static int nv_rs_platform_cb_read32(void *ctx, u32 offset, u32 *value)
{
    return nv_rs_platform_read32((struct nv_rs_platform_gpu *)ctx, (u64)offset, value);
}

static int nv_rs_platform_cb_write32(void *ctx, u32 offset, u32 value)
{
    return nv_rs_platform_write32((struct nv_rs_platform_gpu *)ctx, (u64)offset, value);
}

static void nv_rs_platform_cb_delay_us(u32 us)
{
    udelay(us);
}

void nv_rs_platform_free_fb_scratch(struct nv_rs_platform_gpu *g)
{
    if (!g || !g->pdev)
        return;
    if (g->fb_flush_cpu) {
        dma_free_coherent(&g->pdev->dev, NV_RS_GV11B_INST_BLOCK_BYTES,
                          g->fb_flush_cpu, g->fb_flush_dma);
        g->fb_flush_cpu = NULL;
    }
    if (g->fb_debug_wr_cpu) {
        dma_free_coherent(&g->pdev->dev, NV_RS_GV11B_INST_BLOCK_BYTES,
                          g->fb_debug_wr_cpu, g->fb_debug_wr_dma);
        g->fb_debug_wr_cpu = NULL;
    }
    if (g->fb_debug_rd_cpu) {
        dma_free_coherent(&g->pdev->dev, NV_RS_GV11B_INST_BLOCK_BYTES,
                          g->fb_debug_rd_cpu, g->fb_debug_rd_dma);
        g->fb_debug_rd_cpu = NULL;
    }
    g->fb_flush_dma = 0;
    g->fb_debug_wr_dma = 0;
    g->fb_debug_rd_dma = 0;
    g->fb_ready = false;
}

static int nv_rs_platform_alloc_fb_page(struct nv_rs_platform_gpu *g, void **cpu_out, dma_addr_t *dma_out)
{
    void *cpu;
    dma_addr_t dma = 0;

    if (*cpu_out)
        return 0;
    cpu = dma_alloc_coherent(&g->pdev->dev, NV_RS_GV11B_INST_BLOCK_BYTES, &dma, GFP_KERNEL);
    if (!cpu)
        return -ENOMEM;
    memset(cpu, 0, NV_RS_GV11B_INST_BLOCK_BYTES);
    *cpu_out = cpu;
    *dma_out = dma;
    return 0;
}

int nv_rs_platform_fb_bringup(struct nv_rs_platform_gpu *g)
{
    int err;

    if (!g || !g->pdev)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    err = nv_rs_gv11b_acr_probe(g, nv_rs_platform_cb_read32, nv_rs_platform_cb_write32,
                                &g->priv_sec_en, &g->sec_debug_en,
                                &g->wpr1_start, &g->wpr1_end);
    if (err < 0)
        return err;
    err = nv_rs_platform_alloc_fb_page(g, &g->fb_flush_cpu, &g->fb_flush_dma);
    if (err < 0)
        goto fail;
    err = nv_rs_platform_alloc_fb_page(g, &g->fb_debug_wr_cpu, &g->fb_debug_wr_dma);
    if (err < 0)
        goto fail;
    err = nv_rs_platform_alloc_fb_page(g, &g->fb_debug_rd_cpu, &g->fb_debug_rd_dma);
    if (err < 0)
        goto fail;
    err = nv_rs_gv11b_fb_bringup(g, nv_rs_platform_cb_read32, nv_rs_platform_cb_write32,
                                 (u64)g->fb_flush_dma, (u64)g->fb_debug_wr_dma,
                                 (u64)g->fb_debug_rd_dma, 1U, g->priv_sec_en);
    if (err < 0)
        goto fail;
    err = nv_rs_gv11b_mmu_invalidate_pdb(g, nv_rs_platform_cb_read32, nv_rs_platform_cb_write32,
                                         (u64)g->inst_dma, 1U);
    if (err < 0)
        goto fail;
    g->fb_ready = true;
    return 0;

fail:
    nv_rs_platform_free_fb_scratch(g);
    return err;
}

void nv_rs_platform_free_acr_blob(struct nv_rs_platform_gpu *g)
{
    if (!g || !g->pdev)
        return;
    if (g->acr_blob_cpu) {
        dma_free_coherent(&g->pdev->dev, NV_RS_GV11B_WPR_BLOB_BYTES,
                          g->acr_blob_cpu, g->acr_blob_dma);
        g->acr_blob_cpu = NULL;
    }
    g->acr_blob_dma = 0;
    g->acr_blob_size = 0;
    g->acr_ran = false;
}

int nv_rs_platform_acr_bringup(struct nv_rs_platform_gpu *g)
{
    u8 *acr_mut;
    size_t acr_len;
    u32 pmc_en = 0U, mb0 = 0U, mb1 = 0U, bar0_err = 0U, ecc = 0U, need_en;
    int err;

    if (!g || !g->pdev)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    if (g->wpr1_start == 0ULL || g->wpr1_end <= g->wpr1_start) {
        dev_warn(&g->pdev->dev,
                 "nvidia_rs: GV11B WPR1 absent (0x%llx..0x%llx); skipping PMU HS ACR\n",
                 (unsigned long long)g->wpr1_start, (unsigned long long)g->wpr1_end);
        g->acr_ran = false;
        return 0;
    }
    if (!g->fw_loaded || !g->fw_blobs[0] || !g->fw_blobs[5] || !g->fw_blobs[6] ||
        !g->fw_blobs[7] || !g->fw_blobs[8] || !g->fw_blobs[9])
        return -EINVAL;
    need_en = NV_RS_PMC_ENABLE_PFIFO_BIT | NV_RS_PMC_ENABLE_PGRAPH_BIT;
    err = nv_rs_platform_read32(g, NV_RS_PMC_ENABLE_OFF, &pmc_en);
    if (err < 0)
        return err;
    if ((pmc_en & need_en) != need_en) {
        u32 next_en = pmc_en | need_en;
        err = nv_rs_platform_write32(g, NV_RS_PMC_ENABLE_OFF, next_en);
        if (err < 0)
            return err;
        udelay(20);
        (void)nv_rs_platform_read32(g, NV_RS_PMC_ENABLE_OFF, &next_en);
        dev_info(&g->pdev->dev,
                 "nvidia_rs: GV11B PMC_ENABLE 0x%08x -> 0x%08x\n",
                 pmc_en, next_en);
    }
    if (!g->acr_blob_cpu) {
        g->acr_blob_cpu = dma_alloc_coherent(&g->pdev->dev, NV_RS_GV11B_WPR_BLOB_BYTES,
                                             &g->acr_blob_dma, GFP_KERNEL);
        if (!g->acr_blob_cpu)
            return -ENOMEM;
    }
    err = nv_rs_gv11b_compose_wpr_blob(
        g->fw_blobs[5]->data, g->fw_blobs[5]->size,
        g->fw_blobs[6]->data, g->fw_blobs[6]->size,
        g->fw_blobs[7]->data, g->fw_blobs[7]->size,
        g->fw_blobs[8]->data, g->fw_blobs[8]->size,
        g->fw_blobs[9]->data, g->fw_blobs[9]->size,
        g->wpr1_start, g->wpr1_end,
        (u8 *)g->acr_blob_cpu, NV_RS_GV11B_WPR_BLOB_BYTES, &g->acr_blob_size);
    if (err < 0) {
        dev_err(&g->pdev->dev,
                "nvidia_rs: GV11B compose_wpr_blob failed err=%d wpr=0x%llx..0x%llx\n",
                err, (unsigned long long)g->wpr1_start, (unsigned long long)g->wpr1_end);
        nv_rs_platform_free_acr_blob(g);
        return err;
    }
    wmb();
    acr_len = g->fw_blobs[0]->size;
    acr_mut = kvzalloc(acr_len, GFP_KERNEL);
    if (!acr_mut) {
        nv_rs_platform_free_acr_blob(g);
        return -ENOMEM;
    }
    memcpy(acr_mut, g->fw_blobs[0]->data, acr_len);
    err = nv_rs_gv11b_acr_run_pmu(g, nv_rs_platform_cb_read32, nv_rs_platform_cb_write32,
                                  nv_rs_platform_cb_delay_us, acr_mut, acr_len,
                                  g->wpr1_start, g->wpr1_end, (u64)g->inst_dma,
                                  (u64)g->acr_blob_dma, g->acr_blob_size,
                                  1U, g->sec_debug_en, &mb0, &mb1, &bar0_err, &ecc);
    kvfree(acr_mut);
    g->acr_mailbox0 = mb0;
    g->acr_mailbox1 = mb1;
    g->acr_bar0_err = bar0_err;
    g->acr_ecc_status = ecc;
    if (err < 0) {
        dev_err(&g->pdev->dev,
                "nvidia_rs: GV11B PMU HS ACR failed err=%d blob_dma=0x%llx blob_sz=%u dbg=%u mb0=0x%08x mb1=0x%08x bar0_err=0x%08x ecc=0x%08x\n",
                err, (unsigned long long)g->acr_blob_dma, g->acr_blob_size,
                g->sec_debug_en, mb0, mb1, bar0_err, ecc);
        nv_rs_platform_free_acr_blob(g);
        return err;
    }
    g->acr_ran = true;
    dev_info(&g->pdev->dev,
             "nvidia_rs: GV11B PMU HS ACR OK blob_dma=0x%llx blob_sz=%u dbg=%u mb0=0x%08x mb1=0x%08x bar0_err=0x%08x ecc=0x%08x\n",
             (unsigned long long)g->acr_blob_dma, g->acr_blob_size,
             g->sec_debug_en, mb0, mb1, bar0_err, ecc);
    return 0;
}

int nv_rs_platform_gr_bringup(struct nv_rs_platform_gpu *g)
{
    u32 img_sz = 0U;
    u8 ecc_en = 0U;
    int err;

    if (!g || !g->pdev)
        return -EINVAL;
    if (nv_rs_platform_is_removed(g))
        return -ENODEV;
    err = nv_rs_gv11b_gr_bringup(g, nv_rs_platform_cb_read32, nv_rs_platform_cb_write32,
                                 nv_rs_platform_cb_delay_us,
                                 g->acr_ran ? 1U : 0U, 0U, 0xfU,
                                 &img_sz, &ecc_en, g->gr_ecc_status);
    if (err < 0) {
        dev_err(&g->pdev->dev,
                "nvidia_rs: GV11B GR bringup failed err=%d acr=%u\n",
                err, g->acr_ran ? 1U : 0U);
        return err;
    }
    g->gr_image_size = img_sz;
    g->gr_ecc_enabled = ecc_en;
    g->gr_ready = true;
    return 0;
}

static void nv_rs_platform_teardown_interfaces(struct nv_rs_platform_gpu *g)
{
    if (g->hwmon_registered) {
        nv_rs_hwmon_unregister_dev(&g->pdev->dev);
        g->hwmon_registered = false;
    }
    if (g->rmapi_registered) {
        nv_rs_rmapi_node_gpu_remove_by_bdf(NV_RS_PLAT_DOMAIN, NV_RS_PLAT_BUS,
                                           NV_RS_PLAT_SLOT);
        g->rmapi_registered = false;
    }
}

static int nv_rs_platform_probe(struct platform_device *pdev)
{
    struct device *dev = &pdev->dev;
    struct nv_rs_platform_gpu *g;
    struct resource *res0;
    struct resource *res1;
    int err;

    if (!tegra_gv11b)
        return -ENODEV;

    res0 = platform_get_resource(pdev, IORESOURCE_MEM, 0);
    if (!res0 || resource_size(res0) < NV_RS_PLAT_MIN_BAR0)
        return -ENXIO;

    g = kzalloc(sizeof(*g), GFP_KERNEL);
    if (!g)
        return -ENOMEM;

    kref_init(&g->refcount);
    g->pdev = pdev;
    mutex_init(&g->access);
    g->bar0_phys = res0->start;
    g->bar0_len = resource_size(res0);
    g->bar0 = devm_ioremap_resource(dev, res0);
    if (IS_ERR(g->bar0)) {
        err = PTR_ERR(g->bar0);
        dev_err(dev, "nvidia_rs: GV11B bar0 ioremap failed (%d)\n", err);
        goto fail_alloc;
    }

    res1 = platform_get_resource(pdev, IORESOURCE_MEM, 1);
    if (res1 && resource_size(res1) > 0) {
        g->bar1_phys = res1->start;
        g->bar1_len = resource_size(res1);
        g->bar1 = devm_ioremap_resource(dev, res1);
        if (IS_ERR(g->bar1)) {
            err = PTR_ERR(g->bar1);
            dev_err(dev, "nvidia_rs: GV11B bar1 ioremap failed (%d)\n", err);
            goto fail_alloc;
        }
    }

    if (!dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40)))
        g->dma_bits = 40;
    else if (!dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36)))
        g->dma_bits = 36;
    else if (!dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32)))
        g->dma_bits = 32;
    else {
        err = -EIO;
        dev_err(dev, "nvidia_rs: GV11B dma_set_mask failed (%d)\n", err);
        goto fail_alloc;
    }

    g->clk_gpu = devm_clk_get_optional(dev, "gpu");
    if (IS_ERR(g->clk_gpu)) {
        err = PTR_ERR(g->clk_gpu);
        dev_err(dev, "nvidia_rs: GV11B clk_get gpu failed (%d)\n", err);
        goto fail_alloc;
    }
    g->clk_pwr = devm_clk_get_optional(dev, "pwr");
    if (IS_ERR(g->clk_pwr)) {
        err = PTR_ERR(g->clk_pwr);
        dev_err(dev, "nvidia_rs: GV11B clk_get pwr failed (%d)\n", err);
        goto fail_alloc;
    }
    g->clk_fuse = devm_clk_get_optional(dev, "fuse");
    if (IS_ERR(g->clk_fuse)) {
        err = PTR_ERR(g->clk_fuse);
        dev_err(dev, "nvidia_rs: GV11B clk_get fuse failed (%d)\n", err);
        goto fail_alloc;
    }
    /* Tegra194 BPMP genpd (dev->pm_domain) owns GPU reset via MRQ_PG; direct MRQ_RESET returns -EINVAL. */
    if (!dev->pm_domain) {
        g->rst_gpu = devm_reset_control_get_optional(dev, "gpu");
        if (IS_ERR(g->rst_gpu)) {
            err = PTR_ERR(g->rst_gpu);
            dev_err(dev, "nvidia_rs: GV11B reset_get gpu failed (%d)\n", err);
            goto fail_alloc;
        }
    }

    pm_runtime_enable(dev);
    err = pm_runtime_resume_and_get(dev);
    if (err < 0) {
        dev_err(dev, "nvidia_rs: GV11B pm_runtime_resume_and_get failed (%d)\n", err);
        pm_runtime_disable(dev);
        goto fail_alloc;
    }
    g->pm_active = true;

    if (g->clk_gpu) {
        err = clk_prepare_enable(g->clk_gpu);
        if (err) {
            dev_err(dev, "nvidia_rs: GV11B clk_enable gpu failed (%d)\n", err);
            goto fail_power;
        }
        g->clk_gpu_on = true;
    }
    if (g->clk_pwr) {
        err = clk_prepare_enable(g->clk_pwr);
        if (err) {
            dev_err(dev, "nvidia_rs: GV11B clk_enable pwr failed (%d)\n", err);
            goto fail_power;
        }
        g->clk_pwr_on = true;
    }
    if (g->clk_fuse) {
        err = clk_prepare_enable(g->clk_fuse);
        if (err) {
            dev_err(dev, "nvidia_rs: GV11B clk_enable fuse failed (%d)\n", err);
            goto fail_power;
        }
        g->clk_fuse_on = true;
    }
    if (g->rst_gpu) {
        err = reset_control_deassert(g->rst_gpu);
        if (err) {
            dev_err(dev, "nvidia_rs: GV11B reset_deassert gpu failed (%d)\n", err);
            goto fail_power;
        }
        g->reset_deasserted = true;
    }

    g->irq_stall = platform_get_irq(pdev, 0);
    if (g->irq_stall < 0) {
        err = g->irq_stall;
        dev_err(dev, "nvidia_rs: GV11B platform_get_irq(0) failed (%d)\n", err);
        goto fail_power;
    }
    g->irq_nonstall = platform_get_irq_optional(pdev, 1);

    g->boot0 = readl((const volatile char __iomem *)g->bar0 + NV_RS_PMC_BOOT_0_OFF);
    g->boot42 = readl((const volatile char __iomem *)g->bar0 + NV_RS_PMC_BOOT_42_OFF);
    if (g->boot0 == U32_MAX || g->boot42 == U32_MAX ||
        !nv_rs_platform_is_gv11b(g->boot42)) {
        dev_err(dev, "unexpected platform GPU identity boot0=0x%08x boot42=0x%08x\n",
                g->boot0, g->boot42);
        err = -ENODEV;
        goto fail_power;
    }

    platform_set_drvdata(pdev, g);
    {
        u16 chip_dev = (u16)((g->boot42 >> 20) & NV_RS_GV11B_BOOT42_CHIP_MASK);
        struct nv_rs_rmapi_gpu_desc rmapi_desc = {
            .dev = dev,
            .domain = NV_RS_PLAT_DOMAIN,
            .bus = NV_RS_PLAT_BUS,
            .slot = NV_RS_PLAT_SLOT,
            .function = NV_RS_PLAT_FUNC,
            .vendor = NV_RS_GV11B_PCI_VENDOR,
            .device = chip_dev ? chip_dev : NV_RS_GV11B_PCI_DEVICE,
            .subsystem_vendor = NV_RS_GV11B_PCI_VENDOR,
            .subsystem = chip_dev ? chip_dev : NV_RS_GV11B_PCI_DEVICE,
            .revision = (u8)(g->boot0 & 0xffU),
            .irq = (g->irq_stall > 0) ? (u32)g->irq_stall : 0U,
            .bar0 = (u64)g->bar0_phys,
            .bar0_size = (u64)g->bar0_len,
            .bar1 = (u64)g->bar1_phys,
            .bar1_size = (u64)g->bar1_len,
            .boot0 = g->boot0,
            .dma_bits = (u8)g->dma_bits,
            .read32 = nv_rs_platform_rmapi_read32,
            .release = nv_rs_platform_rmapi_release,
            .cookie = g,
        };
        int rmapi_err;

        kref_get(&g->refcount);
        rmapi_err = nv_rs_rmapi_node_gpu_add_desc(&rmapi_desc);
        if (rmapi_err < 0) {
            kref_put(&g->refcount, nv_rs_platform_free);
            dev_warn(dev, "nvidia_rs: GV11B not listed on RM API control node (%d)\n",
                     rmapi_err);
        } else {
            g->rmapi_registered = true;
        }
    }
    nv_rs_platform_hwmon_init(g);
    if (tegra_gv11b_bringup >= 1U) {
        err = nv_rs_platform_load_gv11b_fw(g);
        if (err < 0)
            goto fail_bringup;
        err = nv_rs_platform_alloc_inst_block(g, NULL, NULL);
        if (err < 0)
            goto fail_bringup;
        err = nv_rs_platform_irq_register(g);
        if (err < 0)
            goto fail_bringup;
    }
    if (tegra_gv11b_bringup >= 2U) {
        err = nv_rs_platform_bind_bar2(g);
        if (err < 0)
            goto fail_bringup;
    }
    if (tegra_gv11b_bringup >= 3U) {
        err = nv_rs_platform_fb_bringup(g);
        if (err < 0)
            goto fail_bringup;
    }
    if (tegra_gv11b_bringup >= 4U) {
        err = nv_rs_platform_acr_bringup(g);
        if (err < 0)
            goto fail_bringup;
    }
    if (tegra_gv11b_bringup >= 5U) {
        err = nv_rs_platform_gr_bringup(g);
        if (err < 0)
            goto fail_bringup;
    }
    dev_info(dev,
             "nvidia_rs: GV11B platform probe boot0=0x%08x boot42=0x%08x dma=%u-bit irq=%d bringup=%u fw=%u bar2=0x%08x hwmon=%u fb=%u priv=%u dbg=%u wpr1=0x%llx..0x%llx blob_sz=%u acr=%u gr=%u img_sz=%u ecc=%u\n",
             g->boot0, g->boot42, g->dma_bits, g->irq_stall, tegra_gv11b_bringup,
             g->fw_loaded ? 1U : 0U, g->bar2_block_reg, g->hwmon_registered ? 1U : 0U,
             g->fb_ready ? 1U : 0U, g->priv_sec_en, g->sec_debug_en,
             (unsigned long long)g->wpr1_start, (unsigned long long)g->wpr1_end,
             g->acr_blob_size, g->acr_ran ? 1U : 0U, g->gr_ready ? 1U : 0U,
             g->gr_image_size, g->gr_ecc_enabled);
    return 0;

fail_bringup:
    platform_set_drvdata(pdev, NULL);
    nv_rs_platform_teardown_interfaces(g);
fail_power:
    nv_rs_platform_quiesce(g);
fail_alloc:
    kref_put(&g->refcount, nv_rs_platform_free);
    return err;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 11, 0)
static void nv_rs_platform_remove(struct platform_device *pdev)
#else
static int nv_rs_platform_remove(struct platform_device *pdev)
#endif
{
    struct nv_rs_platform_gpu *g = platform_get_drvdata(pdev);

    if (g) {
        mutex_lock(&g->access);
        WRITE_ONCE(g->removed, true);
        mutex_unlock(&g->access);
        platform_set_drvdata(pdev, NULL);
        nv_rs_platform_teardown_interfaces(g);
        nv_rs_platform_quiesce(g);
        kref_put(&g->refcount, nv_rs_platform_free);
    }
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 11, 0)
    return 0;
#endif
}

static const struct of_device_id nv_rs_platform_of_match[] = {
    { .compatible = "nvidia,gv11b" },
    { /* sentinel */ }
};
/* No MODULE_DEVICE_TABLE(of, ...): opt-in only (tegra_gv11b=1), never competes with nvgpu. */

static struct platform_driver nv_rs_platform_driver = {
    .probe = nv_rs_platform_probe,
    .remove = nv_rs_platform_remove,
    .driver = {
        .name = "nvidia_rs_gv11b",
        .of_match_table = nv_rs_platform_of_match,
    },
};

int nv_rs_platform_driver_register(void)
{
    int err;

    if (!tegra_gv11b)
        return 0;

    err = platform_driver_register(&nv_rs_platform_driver);
    if (!err)
        platform_driver_registered = true;
    return err;
}

void nv_rs_platform_driver_unregister(void)
{
    if (!platform_driver_registered)
        return;

    platform_driver_unregister(&nv_rs_platform_driver);
    platform_driver_registered = false;
}
