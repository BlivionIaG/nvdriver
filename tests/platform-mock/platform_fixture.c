// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NV_RS_PLATFORM_HOST_FIXTURE 1
#include "platform_driver.c"

static void put32(u8 *b, size_t off, u32 v) {
    b[off] = (u8)(v & 0xffU);
    b[off + 1] = (u8)((v >> 8) & 0xffU);
    b[off + 2] = (u8)((v >> 16) & 0xffU);
    b[off + 3] = (u8)((v >> 24) & 0xffU);
}

/* Host shims for testing rmapi_plat_io.h directly alongside platform_driver.c. */
typedef int64_t loff_t;
typedef unsigned int vm_fault_t;
#define PAGE_SHIFT 12
#define PAGE_SIZE (1ULL << PAGE_SHIFT)
#define MAX_LFS_FILESIZE ((loff_t)0x7fffffffffffffffLL)
#define VM_FAULT_NOPAGE 0x0100U
#define VM_FAULT_SIGBUS 0x0002U
#define NV_RS_RMAPI_MAX_GPUS 32
#define DEFINE_MUTEX(name) struct mutex name = { 0 }

struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD(name) struct list_head name = { &(name), &(name) }
static inline void list_add_tail(struct list_head *new_entry, struct list_head *head)
{
    struct list_head *prev = head->prev;
    prev->next = new_entry;
    new_entry->prev = prev;
    new_entry->next = head;
    head->prev = new_entry;
}
static inline void list_del_init(struct list_head *entry)
{
    entry->prev->next = entry->next;
    entry->next->prev = entry->prev;
    entry->next = entry;
    entry->prev = entry;
}
static inline int list_empty(const struct list_head *head) { return head->next == head; }
#define list_for_each_entry(pos, head, member) \
    for (pos = container_of((head)->next, __typeof__(*pos), member); \
         &pos->member != (head); \
         pos = container_of(pos->member.next, __typeof__(*pos), member))

struct address_space { int dummy; };
struct file { struct address_space *f_mapping; int refs; };
static inline struct file *get_file(struct file *f) { f->refs++; return f; }
static inline void fput(struct file *f) { f->refs--; }

struct vm_area_struct;
struct vm_fault { struct vm_area_struct *vma; unsigned long address; unsigned long pgoff; };
struct vm_operations_struct {
    void (*open)(struct vm_area_struct *);
    void (*close)(struct vm_area_struct *);
    vm_fault_t (*fault)(struct vm_fault *);
};
struct vm_area_struct {
    unsigned long vm_start;
    unsigned long vm_end;
    unsigned long vm_pgoff;
    unsigned long vm_page_prot;
    void *vm_private_data;
    const struct vm_operations_struct *vm_ops;
};

static int nv_rs_mock_vma_allocs;
static void *nv_rs_mock_vma_alloc(size_t sz)
{
    nv_rs_mock_vma_allocs++;
    return calloc(1, sz);
}
static void nv_rs_mock_vma_free(void *p)
{
    if (p) {
        nv_rs_mock_vma_allocs--;
        free(p);
    }
}
#undef kzalloc
#undef kfree
#define kzalloc(sz, flags) ((void)(flags), nv_rs_mock_vma_alloc(sz))
#define kfree(p) nv_rs_mock_vma_free(p)

static int nv_rs_mock_pfn_inserts;
static unsigned long nv_rs_mock_last_pfn;
static vm_fault_t vmf_insert_pfn_prot(struct vm_area_struct *vma, unsigned long addr,
                                      unsigned long pfn, unsigned long prot)
{
    (void)vma;
    (void)addr;
    (void)prot;
    nv_rs_mock_pfn_inserts++;
    nv_rs_mock_last_pfn = pfn;
    return VM_FAULT_NOPAGE;
}

static struct {
    struct address_space *mapping;
    loff_t start;
    loff_t len;
} nv_rs_mock_zaps[8];
static int nv_rs_mock_zap_count;
static void unmap_mapping_range(struct address_space *mapping, loff_t holebegin,
                                loff_t holelen, int even_cows)
{
    (void)even_cows;
    assert(nv_rs_mock_zap_count < 8);
    nv_rs_mock_zaps[nv_rs_mock_zap_count].mapping = mapping;
    nv_rs_mock_zaps[nv_rs_mock_zap_count].start = holebegin;
    nv_rs_mock_zaps[nv_rs_mock_zap_count].len = holelen;
    nv_rs_mock_zap_count++;
}

static bool nv_rs_mock_plat_node_is_live;
static unsigned int nv_rs_mock_plat_node_gen = 1;
static bool nv_rs_rmapi_plat_node_live(int gpu, unsigned int generation)
{
    return gpu == 0 && nv_rs_mock_plat_node_is_live && generation == nv_rs_mock_plat_node_gen;
}

#include "rmapi_plat_io.h"

static void test_platform_io_vma_revocation(void)
{
    struct address_space mapping = { 0 };
    struct file f = { .f_mapping = &mapping, .refs = 1 };
    struct vm_area_struct vma1 = { .vm_start = 0x10000, .vm_end = 0x12000 };
    struct vm_area_struct vma2 = { .vm_start = 0x20000, .vm_end = 0x21000 };
    struct vm_area_struct vma1_copy;
    struct vm_fault vmf;

    nv_rs_mock_plat_node_is_live = true;
    nv_rs_mock_plat_node_gen = 7;

    /* Map platform IO and touch page 1 while live. */
    assert(nv_rs_rmapi_plat_io_mmap_setup(&f, &vma1, 0, 7, 0x17000000ULL, 0x2000) == 0);
    assert(vma1.vm_pgoff >= (1UL << 20));
    assert(vma1.vm_ops == &nv_rs_rmapi_plat_io_vm_operations);
    vmf = (struct vm_fault){ .vma = &vma1, .address = vma1.vm_start + PAGE_SIZE, .pgoff = vma1.vm_pgoff + 1 };
    assert(vma1.vm_ops->fault(&vmf) == VM_FAULT_NOPAGE);
    assert(nv_rs_mock_pfn_inserts == 1);
    assert(nv_rs_mock_last_pfn == ((0x17000000ULL + PAGE_SIZE) >> PAGE_SHIFT));

    /* Fork/copy VMA then close original: copied VMA stays active while live. */
    vma1_copy = vma1;
    vma1_copy.vm_ops->open(&vma1_copy);
    vma1.vm_ops->close(&vma1);
    vmf = (struct vm_fault){ .vma = &vma1_copy, .address = vma1_copy.vm_start, .pgoff = vma1_copy.vm_pgoff };
    assert(vma1_copy.vm_ops->fault(&vmf) == VM_FAULT_NOPAGE);
    assert(nv_rs_mock_pfn_inserts == 2);
    assert(nv_rs_mock_last_pfn == (0x17000000ULL >> PAGE_SHIFT));

    /* Second mapping admitted just before removal (never faulted yet, racing remove). */
    assert(nv_rs_rmapi_plat_io_mmap_setup(&f, &vma2, 0, 7, 0x17004000ULL, 0x1000) == 0);

    /* Remove device and revoke platform IO VMAs before quiesce. */
    nv_rs_mock_plat_node_is_live = false;
    nv_rs_rmapi_revoke_gpu_plat_io(0, 7);
    assert(f.refs == 1);
    assert(nv_rs_mock_zap_count == 2);
    assert(nv_rs_mock_zaps[0].mapping == &mapping &&
           nv_rs_mock_zaps[0].start == (loff_t)vma1_copy.vm_pgoff * (loff_t)PAGE_SIZE &&
           nv_rs_mock_zaps[0].len == 0x2000);
    assert(nv_rs_mock_zaps[1].mapping == &mapping &&
           nv_rs_mock_zaps[1].start == (loff_t)vma2.vm_pgoff * (loff_t)PAGE_SIZE &&
           nv_rs_mock_zaps[1].len == 0x1000);

    /* Existing copied mapping and unfaulted racing mapping both lose access on fault. */
    vmf = (struct vm_fault){ .vma = &vma1_copy, .address = vma1_copy.vm_start, .pgoff = vma1_copy.vm_pgoff };
    assert(vma1_copy.vm_ops->fault(&vmf) == VM_FAULT_SIGBUS);
    vmf = (struct vm_fault){ .vma = &vma2, .address = vma2.vm_start, .pgoff = vma2.vm_pgoff };
    assert(vma2.vm_ops->fault(&vmf) == VM_FAULT_SIGBUS);
    assert(nv_rs_mock_pfn_inserts == 2);

    /* New mmap fails after removal or with stale generation without leaking tracking state. */
    struct vm_area_struct vma_bad = { .vm_start = 0x30000, .vm_end = 0x31000 };
    assert(nv_rs_rmapi_plat_io_mmap_setup(&f, &vma_bad, 0, 7, 0x17000000ULL, 0x1000) == -ENODEV);
    nv_rs_mock_plat_node_is_live = true;
    nv_rs_mock_plat_node_gen = 8;
    assert(nv_rs_rmapi_plat_io_mmap_setup(&f, &vma_bad, 0, 7, 0x17000000ULL, 0x1000) == -ENODEV);

    /* Close remaining VMAs and confirm complete list & allocation cleanup. */
    vma1_copy.vm_ops->close(&vma1_copy);
    vma2.vm_ops->close(&vma2);
    assert(list_empty(&nv_rs_rmapi_plat_io_vmas));
    assert(nv_rs_mock_vma_allocs == 0);
}

int main(void) {
    static u32 bar0[0x2000 / 4];
    struct platform_device pdev;
    struct clk c_gpu = { .rate_hz = 675000000UL }, c_pwr = {0}, c_fuse = {0};
    struct reset_control rst = {0};
    struct nv_rs_platform_gpu *g;
    u32 val = 0;
    u64 phys = 0, len = 0;

    memset(&pdev, 0, sizeof(pdev));
    pdev.name = "17000000.gpu";
    pdev.res[0].start = 0x17000000ULL;
    pdev.res[0].end = 0x17001fffULL;
    pdev.res[0].flags = IORESOURCE_MEM;
    pdev.num_resources = 1;
    pdev.irqs[0] = 70;
    pdev.irqs[1] = 71;
    pdev.num_irqs = 2;
    pdev.clk_gpu = &c_gpu;
    pdev.clk_pwr = &c_pwr;
    pdev.clk_fuse = &c_fuse;
    pdev.rst_gpu = &rst;
    pdev.mmio_bar0 = bar0;

    bar0[0] = 0x15b000a2U;
    bar0[0xa00 / 4] = 0x15b000a2U;

    /* Default opt-in off: must neither register nor bind. */
    assert(nv_rs_platform_driver_register() == 0);
    assert(nv_rs_mock_plat_registered == 0);
    assert(nv_rs_platform_probe(&pdev) == -ENODEV);

    /* Enable tegra_gv11b=1 and probe GV11B. */
    tegra_gv11b = true;
    assert(nv_rs_platform_driver_register() == 0);
    assert(nv_rs_mock_plat_registered == 1);
    assert(nv_rs_platform_probe(&pdev) == 0);
    g = (struct nv_rs_platform_gpu *)platform_get_drvdata(&pdev);
    assert(g != NULL);
    assert(nv_rs_platform_boot0(g) == 0x15b000a2U);
    assert(nv_rs_platform_boot42(g) == 0x15b000a2U);
    assert(nv_rs_platform_is_gv11b(nv_rs_platform_boot42(g)));
    assert(nv_rs_platform_dma_bits(g) == 40U);
    assert(nv_rs_platform_irq_stall(g) == 70);
    assert(nv_rs_platform_irq_nonstall(g) == 71);
    assert(c_gpu.enabled == 1 && c_pwr.enabled == 1 && c_fuse.enabled == 1);
    assert(rst.deasserted == 1);
    assert(pdev.dev.pm_enabled && pdev.dev.pm_usage == 1);
    assert(nv_rs_platform_bar0_info(g, &phys, &len) == 0);
    assert(phys == 0x17000000ULL && len == 0x2000ULL);
#ifndef ENOSPC
#define ENOSPC 28
#endif
    assert(nv_rs_mock_rmapi_registered == 1);
    assert(nv_rs_mock_hwmon_registered == 1);
    assert(nv_rs_mock_hwmon_gpu_id == NV_RS_PLAT_GPU_ID);
    assert(nv_rs_mock_hwmon_cap_mw == 15000U && nv_rs_mock_hwmon_tmax == 95U && nv_rs_mock_hwmon_tcrit == 105U);
    assert(nv_rs_mock_hwmon_sample.gpc_mhz == 675U);
    assert(nv_rs_mock_rmapi_early_read_rc == 0 && nv_rs_mock_rmapi_early_boot42 == 0x15b000a2U);
    assert(nv_rs_mock_rmapi_desc.domain == NV_RS_PLAT_DOMAIN);
    assert(nv_rs_mock_rmapi_desc.device == NV_RS_GV11B_PCI_DEVICE);
    assert(nv_rs_mock_rmapi_desc.boot0 == 0x15b000a2U);
    assert(nv_rs_mock_rmapi_desc.dma_bits == 40U);
    assert(nv_rs_mock_rmapi_desc.bar0 == 0x17000000ULL);
    assert(nv_rs_mock_rmapi_read32 != NULL);
    assert(nv_rs_mock_rmapi_read32(nv_rs_mock_rmapi_cookie, 0xa00, &val) == 0 && val == 0x15b000a2U);
    assert(nv_rs_platform_write32(g, 0x100, 0x1234abcdU) == 0);
    assert(nv_rs_platform_read32(g, 0x100, &val) == 0 && val == 0x1234abcdU);
    assert(nv_rs_platform_read32(g, 0x101, &val) == -EINVAL);
    assert(nv_rs_platform_read32(g, 0x2000, &val) == -ERANGE);

    nv_rs_platform_remove(&pdev);
    assert(nv_rs_mock_rmapi_registered == 0);
    assert(nv_rs_mock_hwmon_registered == 0);
    assert(nv_rs_mock_rmapi_read32 == NULL);
    assert(!nv_rs_mock_gpu_in_use);
    assert(c_gpu.enabled == 0 && c_pwr.enabled == 0 && c_fuse.enabled == 0);
    assert(rst.deasserted == 0);
    assert(!pdev.dev.pm_enabled && pdev.dev.pm_usage == 0);

    /* RMAPI add failure must roll back the reader kref cleanly without leaking g. */
    nv_rs_mock_rmapi_add_fail = -ENOSPC;
    assert(nv_rs_platform_probe(&pdev) == 0);
    assert(nv_rs_mock_rmapi_registered == 0);
    nv_rs_platform_remove(&pdev);
    nv_rs_mock_rmapi_add_fail = 0;
    assert(!nv_rs_mock_gpu_in_use);

    /* All-ones BOOT_0 read must fail probe cleanly even if BOOT_42 looks valid. */
    bar0[0] = U32_MAX;
    bar0[0xa00 / 4] = 0x15b000a2U;
    assert(nv_rs_platform_probe(&pdev) == -ENODEV);
    assert(nv_rs_mock_rmapi_registered == 0);
    assert(!nv_rs_mock_gpu_in_use);
    assert(c_gpu.enabled == 0 && rst.deasserted == 0 && !pdev.dev.pm_enabled);

    /* Non-GV11B chip tuple must fail probe cleanly with full rollback. */
    bar0[0] = 0x15b000a2U;
    bar0[0xa00 / 4] = 0x140000a1U;
    assert(nv_rs_platform_probe(&pdev) == -ENODEV);
    assert(nv_rs_mock_rmapi_registered == 0);
    assert(!nv_rs_mock_gpu_in_use);
    assert(c_gpu.enabled == 0 && rst.deasserted == 0 && !pdev.dev.pm_enabled);

    /* PR-C2: GV11B firmware bundle load/rollback, sysmem BAR2 bind, and platform IRQs. */
    {
        static u8 acr_buf[24832];
        static u8 pmu_bl_buf[1280];
        static u8 sig_buf[108];
        static u8 pmu_desc_buf[0x290];
        static u8 pmu_img_buf[0x500];
        static u8 fecs_buf[528];
        static u8 gpccs_buf[528];
        static u8 net_buf[24];
        static u8 inst_page[4096];
        static struct firmware fw_objs[NV_RS_GV11B_FW_COUNT];
        u64 inst_dma = 0;
        u32 bar2_reg = 0;
        unsigned int i;

        put32(acr_buf, 0x00, 0x10deU);
        put32(acr_buf, 0x04, 1U);
        put32(acr_buf, 0x08, 0x6100U);
        put32(acr_buf, 0x0c, 0x100U);
        put32(acr_buf, 0x10, 0x200U);
        put32(acr_buf, 0x14, 0x5f00U);

        put32(pmu_bl_buf, 0x00, 0x10deU);
        put32(pmu_bl_buf, 0x04, 1U);
        put32(pmu_bl_buf, 0x08, 0x500U);
        put32(pmu_bl_buf, 0x0c, 0x100U);
        put32(pmu_bl_buf, 0x10, 0x200U);
        put32(pmu_bl_buf, 0x14, 0x300U);

        put32(pmu_desc_buf, 0x00, 0x290U);
        put32(pmu_desc_buf, 0x04, 0x400U);
        put32(pmu_desc_buf, 0x54, 0x100U);
        put32(pmu_desc_buf, 0x58, 0x5e00U);
        put32(pmu_desc_buf, 0x5c, 0x5e00U);
        put32(pmu_desc_buf, 0x64, 0x400U);

        put32(fecs_buf, 0x04, 0x100U);
        put32(fecs_buf, 0x08, 0x7e00U);
        put32(fecs_buf, 0x0c, 0x7e00U);

        put32(gpccs_buf, 0x04, 0x100U);
        put32(gpccs_buf, 0x08, 0x3400U);
        put32(gpccs_buf, 0x0c, 0x3400U);

        put32(net_buf, 0x04, 1U);
        put32(net_buf, 0x08, 1U);
        put32(net_buf, 0x0c, 4U);
        put32(net_buf, 0x10, 20U);

        fw_objs[0] = (struct firmware){ .size = sizeof(acr_buf), .data = acr_buf };
        fw_objs[1] = (struct firmware){ .size = sizeof(pmu_bl_buf), .data = pmu_bl_buf };
        fw_objs[2] = (struct firmware){ .size = sizeof(sig_buf), .data = sig_buf };
        fw_objs[3] = (struct firmware){ .size = sizeof(pmu_desc_buf), .data = pmu_desc_buf };
        fw_objs[4] = (struct firmware){ .size = sizeof(pmu_img_buf), .data = pmu_img_buf };
        fw_objs[5] = (struct firmware){ .size = sizeof(fecs_buf), .data = fecs_buf };
        fw_objs[6] = (struct firmware){ .size = sizeof(sig_buf), .data = sig_buf };
        fw_objs[7] = (struct firmware){ .size = sizeof(gpccs_buf), .data = gpccs_buf };
        fw_objs[8] = (struct firmware){ .size = sizeof(sig_buf), .data = sig_buf };
        fw_objs[9] = (struct firmware){ .size = sizeof(net_buf), .data = net_buf };
        for (i = 0; i < NV_RS_GV11B_FW_COUNT; i++)
            nv_rs_mock_fw_table[i] = &fw_objs[i];

        bar0[0] = 0x15b000a2U;
        bar0[0xa00 / 4] = 0x15b000a2U;
        assert(nv_rs_platform_probe(&pdev) == 0);
        g = (struct nv_rs_platform_gpu *)platform_get_drvdata(&pdev);

        /* Partial request_firmware failure must release earlier blobs (0 held). */
        nv_rs_mock_fw_fail_idx = 5;
        assert(nv_rs_platform_load_gv11b_fw(g) == -ENOENT);
        assert(nv_rs_mock_fw_held == 0);
        nv_rs_mock_fw_fail_idx = -1;

        /* Validation failure must also release all 10 blobs cleanly. */
        fw_objs[2].size = 64U;
        assert(nv_rs_platform_load_gv11b_fw(g) == -EINVAL);
        assert(nv_rs_mock_fw_held == 0);
        fw_objs[2].size = sizeof(sig_buf);

        /* Valid bundle loads cleanly and is idempotent. */
        assert(nv_rs_platform_load_gv11b_fw(g) == 0);
        assert(nv_rs_mock_fw_held == NV_RS_GV11B_FW_COUNT);
        assert(nv_rs_platform_load_gv11b_fw(g) == 0);
        assert(nv_rs_mock_fw_held == NV_RS_GV11B_FW_COUNT);

        /* Sysmem BAR2 bind rejects >= 1ULL << 40 DMA addresses without leaking. */
        memset(inst_page, 0xaa, sizeof(inst_page));
        pdev.dev.mock_inst_cpu = inst_page;
        pdev.dev.mock_inst_dma = (1ULL << 40);
        assert(nv_rs_platform_alloc_inst_block(g, &inst_dma, &bar2_reg) == -EINVAL);
        assert(pdev.dev.mock_inst_allocs == pdev.dev.mock_inst_frees);

        /* Valid 40-bit coherent sysmem DMA address succeeds and zeros page. */
        pdev.dev.mock_inst_dma = 0x123450000ULL;
        assert(nv_rs_platform_alloc_inst_block(g, &inst_dma, &bar2_reg) == 0);
        assert(inst_dma == 0x123450000ULL);
        assert(bar2_reg == (0xc0000000U | (2U << 28) | (u32)(inst_dma >> 12)));
        assert(inst_page[0] == 0 && inst_page[4095] == 0);

        /* Platform IRQs mask NV_PMC_INTR_EN_CLEAR_{0,1} on fire without XVE EOI. */
        assert(nv_rs_platform_irq_register(g) == 0);
        assert(nv_rs_mock_irqs[0].active && nv_rs_mock_irqs[1].active);
        bar0[NV_RS_PMC_INTR_EN_CLEAR_0 / 4] = 0;
        bar0[NV_RS_PMC_INTR_EN_CLEAR_1 / 4] = 0;
        bar0[NV_RS_PMC_INTR_0_OFF / 4] = 0x00000101U;
        bar0[NV_RS_PMC_INTR_1_OFF / 4] = 0x00000020U;
        assert(nv_rs_mock_fire_irq(0) == IRQ_HANDLED);
        assert(nv_rs_mock_fire_irq(1) == IRQ_HANDLED);
        assert(bar0[NV_RS_PMC_INTR_EN_CLEAR_0 / 4] == 0x00000101U);
        assert(bar0[NV_RS_PMC_INTR_EN_CLEAR_1 / 4] == 0x00000020U);
        assert(nv_rs_platform_irq_count(g) == 2UL);

        /* remove() tears down IRQs, instance block, hwmon, and all firmware blobs cleanly. */
        nv_rs_platform_remove(&pdev);
        assert(!nv_rs_mock_gpu_in_use);
        assert(nv_rs_mock_hwmon_registered == 0);
        assert(nv_rs_mock_fw_held == 0);
        assert(!nv_rs_mock_irqs[0].active && !nv_rs_mock_irqs[1].active);
        assert(pdev.dev.mock_inst_allocs == pdev.dev.mock_inst_frees);

        /* Staged tegra_gv11b_bringup=2 performs FW + sysmem BAR2 alloc/bind + IRQ during probe. */
        bar0[NV_RS_PBUS_BAR2_BLOCK_OFF / 4] = 0U;
        tegra_gv11b_bringup = 2U;
        assert(nv_rs_platform_probe(&pdev) == 0);
        g = (struct nv_rs_platform_gpu *)platform_get_drvdata(&pdev);
        assert(g != NULL && g->fw_loaded && g->bar2_bound);
        assert(bar0[NV_RS_PBUS_BAR2_BLOCK_OFF / 4] == bar2_reg);
        assert(nv_rs_mock_fw_held == NV_RS_GV11B_FW_COUNT);
        assert(nv_rs_mock_hwmon_registered == 1 && nv_rs_mock_rmapi_registered == 1);
        assert(nv_rs_mock_irqs[0].active && nv_rs_mock_irqs[1].active);
        nv_rs_platform_remove(&pdev);
        assert(!nv_rs_mock_gpu_in_use && nv_rs_mock_fw_held == 0 && nv_rs_mock_hwmon_registered == 0);
        assert(nv_rs_mock_rmapi_registered == 0 && !nv_rs_mock_irqs[0].active);

        /* Staged bringup FW error rolls back hwmon, RMAPI, power, and clocks cleanly. */
        nv_rs_mock_fw_fail_idx = 3;
        assert(nv_rs_platform_probe(&pdev) == -ENOENT);
        nv_rs_mock_fw_fail_idx = -1;
        tegra_gv11b_bringup = 0U;
        assert(!nv_rs_mock_gpu_in_use && nv_rs_mock_hwmon_registered == 0 && nv_rs_mock_rmapi_registered == 0);
        assert(c_gpu.enabled == 0 && rst.deasserted == 0 && !pdev.dev.pm_enabled);

        /* Tegra genpd (pm_domain != NULL) owns GPU reset via MRQ_PG; direct reset_control is skipped. */
        {
            int dummy_genpd = 1;
            pdev.dev.pm_domain = &dummy_genpd;
            rst.deasserted = 0;
            assert(nv_rs_platform_probe(&pdev) == 0);
            assert(rst.deasserted == 0);
            nv_rs_platform_remove(&pdev);
            pdev.dev.pm_domain = NULL;
            assert(!nv_rs_mock_gpu_in_use);
        }

        /* Staged tegra_gv11b_bringup=3..5: FB/privring/MMU + WPR1 skip + WPR1 ACR + GR. */
        {
            u32 *big_bar0 = (u32 *)calloc(0x420000U / 4U, sizeof(u32));
            u8 scratch_pages[3][4096];
            static u8 blob_buf[NV_RS_GV11B_WPR_BLOB_BYTES];
            static u8 net4_buf[64];
            void *saved_bar0 = pdev.mmio_bar0;
            resource_size_t saved_end = pdev.res[0].end;
            const struct firmware *saved_net = fw_objs[9].data ? &fw_objs[9] : NULL;
            struct firmware net4_fw = { .size = sizeof(net4_buf), .data = net4_buf };

            (void)saved_net;
            assert(big_bar0 != NULL);
            put32(net4_buf, 0x04, 4U);
            for (i = 0; i < 4U; i++) {
                put32(net4_buf, 8U + i * 12U, i);
                put32(net4_buf, 8U + i * 12U + 4U, 4U);
                put32(net4_buf, 8U + i * 12U + 8U, 56U);
            }
            memcpy(big_bar0, bar0, sizeof(bar0));
            /* NV_PBUS_BAR2_BLOCK (0x1714), FB_MMU_CTRL PRI FIFO space+empty (0x100c80), fuses/GR */
            big_bar0[0x100c80U / 4U] = (1U << 16) | (1U << 15);
            big_bar0[0x021434U / 4U] = 1U;
            big_bar0[0x021228U / 4U] = 1U;
            big_bar0[0x409800U / 4U] = 0x2000U;
            pdev.mmio_bar0 = big_bar0;
            pdev.res[0].end = pdev.res[0].start + 0x1000000ULL - 1ULL;
            pdev.dev.mock_scratch_cpus[0] = scratch_pages[0];
            pdev.dev.mock_scratch_cpus[1] = scratch_pages[1];
            pdev.dev.mock_scratch_cpus[2] = scratch_pages[2];
            pdev.dev.mock_scratch_dmas[0] = 0x123451000ULL;
            pdev.dev.mock_scratch_dmas[1] = 0x123452000ULL;
            pdev.dev.mock_scratch_dmas[2] = 0x123453000ULL;
            pdev.dev.mock_blob_cpu = blob_buf;
            pdev.dev.mock_blob_dma = 0x123460000ULL;

            /* Case A: WPR1 absent -> Stage 3 succeeds, Stage 4 warns & skips safely, Stage 5 runs deltas+ECC read. */
            nv_rs_mock_wpr_info_lo = 0U;
            nv_rs_mock_wpr_info_hi = 0U;
            tegra_gv11b_bringup = 5U;
            assert(nv_rs_platform_probe(&pdev) == 0);
            g = (struct nv_rs_platform_gpu *)platform_get_drvdata(&pdev);
            assert(g != NULL && g->fb_ready && g->priv_sec_en == 1U && g->wpr1_start == 0ULL);
            assert(!g->acr_ran && g->gr_ready && g->gr_ecc_enabled == 1U && g->gr_image_size == 0U);
            assert(big_bar0[0x100c10U / 4U] == (u32)(0x123451000ULL >> 8));
            assert(big_bar0[0x100cb8U / 4U] == ((u32)((0x123450000ULL >> 12) << 4) | 2U));
            assert(big_bar0[0x409c24U / 4U] == 0x007f0003U);
            assert(pdev.dev.mock_inst_allocs - pdev.dev.mock_inst_frees == 4);
            nv_rs_platform_remove(&pdev);
            assert(pdev.dev.mock_inst_allocs == pdev.dev.mock_inst_frees);
            assert(nv_rs_mock_kv_allocs == nv_rs_mock_kv_frees);
            assert(!nv_rs_mock_gpu_in_use);

            /* Case B: Valid 128 KiB aligned WPR1 -> Stage 4 enables PGRAPH+PFIFO, composes blob, runs ACR, Stage 5 starts FECS. */
            nv_rs_mock_fw_table[9] = &net4_fw;
            nv_rs_mock_wpr_info_lo = 0x00100002U; /* 0x10000000 */
            nv_rs_mock_wpr_info_hi = 0x00101e03U; /* 0x10200000 */
            big_bar0[0x200U / 4U] = 0U;
            big_bar0[0x100cb8U / 4U] = 0U;
            assert(nv_rs_platform_probe(&pdev) == 0);
            g = (struct nv_rs_platform_gpu *)platform_get_drvdata(&pdev);
            assert(g != NULL && g->wpr1_start == 0x10000000ULL && g->wpr1_end == 0x10200000ULL);
            assert((big_bar0[0x200U / 4U] & (NV_RS_PMC_ENABLE_PFIFO_BIT | NV_RS_PMC_ENABLE_PGRAPH_BIT)) ==
                   (NV_RS_PMC_ENABLE_PFIFO_BIT | NV_RS_PMC_ENABLE_PGRAPH_BIT));
            assert(g->acr_ran && g->acr_blob_size == 0x2000U && blob_buf[0] == 3U && blob_buf[24] == 2U);
            assert(g->gr_ready && g->gr_image_size == 0x2000U);
            assert(pdev.dev.mock_inst_allocs - pdev.dev.mock_inst_frees == 5);
            assert(!nv_rs_mock_acr_in_use);
            nv_rs_platform_remove(&pdev);
            nv_rs_mock_fw_table[9] = &fw_objs[9];
            assert(pdev.dev.mock_inst_allocs == pdev.dev.mock_inst_frees);
            assert(nv_rs_mock_kv_allocs == nv_rs_mock_kv_frees);
            assert(!nv_rs_mock_gpu_in_use);

            /* Case C: Stage 3 rollback when FB privring times out (no leaked DMA pages). */
            nv_rs_mock_privring_timeout = true;
            tegra_gv11b_bringup = 3U;
            assert(nv_rs_platform_probe(&pdev) == -ETIMEDOUT);
            nv_rs_mock_privring_timeout = false;
            assert(pdev.dev.mock_inst_allocs == pdev.dev.mock_inst_frees);
            assert(!nv_rs_mock_gpu_in_use);

            tegra_gv11b_bringup = 0U;
            nv_rs_mock_wpr_info_lo = 0U;
            nv_rs_mock_wpr_info_hi = 0U;
            pdev.mmio_bar0 = saved_bar0;
            pdev.res[0].end = saved_end;
            free(big_bar0);
        }
    }

    nv_rs_platform_driver_unregister();
    assert(nv_rs_mock_plat_registered == 0);
    test_platform_io_vma_revocation();
    printf("platform_driver.c host fixture: PASS\n");
    return 0;
}
