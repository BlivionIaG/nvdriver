#!/usr/bin/env python3
"""Host test: nvidia_rs_drm module exit must turn heads off before disconnecting KMS callbacks.

nv_rs_drm_exit() used to call nv_kms.set_drm_callbacks(NULL) first and only then
drm_dev_unplug() + drm_atomic_helper_shutdown() via nv_rs_drm_destroy_device(). The
shutdown commit (and the fbdev framebuffer removal done by drm_dev_unplug()) waits for
vblank/flip_done on every active CRTC, but nv_rs_drm_cb_vblank() is no longer called once
the callbacks are gone. On silicon (RTX 5070 Ti, GB203, two active heads) that cost a
drm_atomic_helper_wait_for_vblanks WARN plus "flip_done timed out" per CRTC and ~27 s per
rmmod; with heads shut down first, nvidia_rs_drm exit took 81 ms.
"""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-drm/nvidia_rs_drm.c"
MODESET_SRC = Path(__file__).resolve().parents[2] / "kernel-open/nvidia-modeset/nvidia_rs_modeset.c"


def strip_c_comments(text):
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)


def extract_c_function(src, signature_prefix):
    start = src.find(signature_prefix)
    if start == -1:
        raise AssertionError(f"missing {signature_prefix!r}")
    brace = src.find("{", start)
    if brace == -1:
        raise AssertionError(f"missing body brace for {signature_prefix!r}")
    depth = 0
    for idx in range(brace, len(src)):
        ch = src[idx]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return src[start : idx + 1]
    raise AssertionError(f"unterminated body for {signature_prefix!r}")


def function_body(src, name):
    m = re.search(rf"\n(?:static )?(?:void|int) (?:__exit |__init )?{name}\(void\)\n\{{(.*?)\n\}}", src, re.S)
    return m.group(1) if m else None


class DrmExitOrder(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        src = SRC.read_text()
        cls.raw_src = src
        cls.exit_body = strip_c_comments(function_body(src, "nv_rs_drm_exit") or "")
        cls.stop_body = strip_c_comments(function_body(src, "nv_rs_drm_stop_and_drain_devices") or "")
        cls.init_body = strip_c_comments(function_body(src, "nv_rs_drm_init") or "")
        cls.register_body = strip_c_comments(extract_c_function(src, "static int nv_rs_drm_register_gpu("))

    def test_exit_and_stop_helper_found(self):
        self.assertTrue(self.exit_body)
        self.assertTrue(self.stop_body)

    def test_exit_calls_stop_and_drain_devices(self):
        exit_body = self.exit_body
        stop = exit_body.find("nv_rs_drm_stop_and_drain_devices()")
        destroy_wq = exit_body.find("destroy_workqueue(nv_rs_fence_wq)")
        self.assertNotEqual(stop, -1, "nv_rs_drm_exit() must call nv_rs_drm_stop_and_drain_devices()")
        if destroy_wq != -1:
            self.assertLess(stop, destroy_wq)

    def test_heads_shut_down_before_callbacks_disconnect(self):
        body = self.stop_body
        shutdown = body.find("drm_atomic_helper_shutdown(")
        disconnect = body.find("set_drm_callbacks(NULL)")
        self.assertNotEqual(disconnect, -1, "set_drm_callbacks(NULL) not found")
        self.assertNotEqual(shutdown, -1, "no drm_atomic_helper_shutdown() in nv_rs_drm_stop_and_drain_devices")
        self.assertLess(shutdown, disconnect,
                        "heads must be shut down while the vblank callback is still connected")

    def test_shutdown_not_under_list_lock(self):
        # nv_rs_drm_cb_vblank() takes nv_rs_drm_list_lock to deliver the vblanks the shutdown
        # commit waits for, so the shutdown itself must run with that lock dropped.
        body = self.stop_body
        shutdown = body.find("drm_atomic_helper_shutdown(")
        before = body[:shutdown]
        self.assertGreaterEqual(before.count("mutex_lock(&nv_rs_drm_list_lock)"), 1)
        self.assertEqual(before.count("mutex_lock(&nv_rs_drm_list_lock)"),
                         before.count("mutex_unlock(&nv_rs_drm_list_lock)"))

    def test_devices_pinned_across_shutdown(self):
        body = self.stop_body
        lock = body.find("mutex_lock(&nv_rs_drm_list_lock)")
        get = body.find("drm_dev_get(")
        unlock = body.find("mutex_unlock(&nv_rs_drm_list_lock)")
        shutdown = body.find("drm_atomic_helper_shutdown(")
        put = body.find("drm_dev_put(")
        disconnect = body.find("set_drm_callbacks(NULL)")
        self.assertNotEqual(lock, -1)
        self.assertLess(lock, get)
        self.assertLess(get, unlock)
        self.assertLess(unlock, shutdown)
        self.assertLess(shutdown, put)
        self.assertLess(put, disconnect)

    def test_init_enumerates_before_deferred_plat_register(self):
        body = self.init_body
        enum_pos = body.find("nv_kms.enumerate_gpus(")
        plat_pos = body.find("if (tegra_gv11b && !plat_seen)")
        self.assertNotEqual(enum_pos, -1, "nv_kms.enumerate_gpus() not found in nv_rs_drm_init")
        self.assertNotEqual(plat_pos, -1, "deferred tegra_gv11b registration guard not found in nv_rs_drm_init")
        self.assertLess(enum_pos, plat_pos, "enumerate_gpus must run before deferred plat registration")

    def test_platform_gpu_classified_render_only_by_identity(self):
        body = self.register_body
        self.assertIn("nv_dev->render_only = (gpu_id == NV_RS_DRM_PLAT_GPU_ID);", body)
        self.assertIn("if (!nv_rs_drm_kms_enabled(nv_dev))", body)
        self.assertIn("driver_features &= ~(DRIVER_MODESET | DRIVER_ATOMIC);", body)


class DrmRmInstanceSelection(unittest.TestCase):
    def test_kms_open_for_rm_device_resolves_rm_instance(self):
        src = MODESET_SRC.read_text(encoding="utf-8")
        query_fn = extract_c_function(src, "static int kms_query_rm_device_instance_for_client(")
        find_fn = extract_c_function(src, "static int kms_find_attached_gpu_by_rm_instance(")
        strict_fn = extract_c_function(src, "static int kms_find_device_instance_strict(")
        open_fn = extract_c_function(src, "static int kms_open_for_rm_device(")

        harness = f"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef uint32_t u32;
#define NV_RS_KMS_MAX_GPUS 32U

struct nv_rs_kms_device {{
    u32 gpu_id;
    u32 h_client;
}};

static bool virtual_display = true;
static u32 mock_reg_count = 0;
static u32 mock_reg_ids[NV_RS_KMS_MAX_GPUS];
static u32 mock_att_count = 0;
static u32 mock_att_ids[NV_RS_KMS_MAX_GPUS];
static u32 mock_att_insts[NV_RS_KMS_MAX_GPUS];
static int mock_open_rc = 0;
static int mock_alloc_root_rc = 0;
static int mock_enum_ctrl_rc = 0;
static int mock_alloc_root_calls = 0;
static int mock_free_calls = 0;
static int mock_close_calls = 0;
static bool mock_shift_on_open = false;
static struct nv_rs_kms_device mock_dev_slots[4];

static u32 kms_enumerate_gpus(u32 *out, u32 max) {{
    u32 n = mock_reg_count < max ? mock_reg_count : max;
    if (n > 0)
        memcpy(out, mock_reg_ids, n * sizeof(u32));
    return n;
}}

static u32 kms_rm_alloc_root(u32 *out_client) {{
    if (mock_alloc_root_rc != 0)
        return (u32)mock_alloc_root_rc;
    mock_alloc_root_calls++;
    *out_client = 0xc0000001U;
    return 0;
}}

static void kms_rm_free(u32 h_root, u32 h_parent, u32 h_old) {{
    (void)h_root;
    (void)h_parent;
    (void)h_old;
    mock_free_calls++;
}}

static u32 kms_rm_control(u32 h_client, u32 h_object, u32 cmd, void *params, u32 size) {{
    u32 i;
    u32 *words = (u32 *)params;

    (void)h_client;
    (void)h_object;
    if (cmd == 0x00000201U) {{
        assert(size == NV_RS_KMS_MAX_GPUS * sizeof(u32));
        if (mock_enum_ctrl_rc != 0)
            return (u32)mock_enum_ctrl_rc;
        for (i = 0; i < NV_RS_KMS_MAX_GPUS; i++)
            words[i] = (i < mock_att_count) ? mock_att_ids[i] : 0xffffffffU;
        return 0;
    }}
    if (cmd == 0x00000205U) {{
        u32 gpu_id = words[0];
        assert(size == 8 * sizeof(u32));
        for (i = 0; i < mock_att_count; i++) {{
            if (mock_att_ids[i] == gpu_id) {{
                words[2] = mock_att_insts[i];
                return 0;
            }}
        }}
        return 1;
    }}
    return 1;
}}

static int kms_open_device(u32 gpu_id, struct nv_rs_kms_device **out_dev) {{
    if (mock_open_rc != 0)
        return mock_open_rc;
    if (mock_shift_on_open && gpu_id == 0x100U) {{
        /* Simulate RM reassigning instance 0 from 0x100 to 0xffff0000 between lookup and open. */
        mock_att_insts[0] = 1U;
        mock_att_insts[1] = 0U;
        mock_shift_on_open = false;
    }}
    mock_dev_slots[0].gpu_id = gpu_id;
    mock_dev_slots[0].h_client = (gpu_id != 0U && mock_att_count > 0U) ? 0xc1d00001U : 0U;
    *out_dev = &mock_dev_slots[0];
    return 0;
}}

static void kms_close_device(struct nv_rs_kms_device *dev) {{
    if (dev)
        mock_close_calls++;
}}

{query_fn}
{find_fn}
{strict_fn}
{open_fn}

int main(void) {{
    struct nv_rs_kms_device *dev = NULL;

    /* Case 1: Registry [0x100, 0xffff0000], RM attached 0xffff0000 -> 0, 0x100 -> 1. */
    mock_reg_count = 2;
    mock_reg_ids[0] = 0x100U;
    mock_reg_ids[1] = 0xffff0000U;
    mock_att_count = 2;
    mock_att_ids[0] = 0xffff0000U;
    mock_att_insts[0] = 0U;
    mock_att_ids[1] = 0x100U;
    mock_att_insts[1] = 1U;
    mock_open_rc = 0;
    virtual_display = true;
    assert(kms_open_for_rm_device(0U, &dev) == 0 && dev != NULL && dev->gpu_id == 0xffff0000U);
    assert(kms_open_for_rm_device(1U, &dev) == 0 && dev != NULL && dev->gpu_id == 0x100U);

    /* Case 2: Failed RM lookup propagates -EIO (never falls back to gpu_ids[0]). */
    mock_alloc_root_rc = 1;
    assert(kms_open_for_rm_device(0U, &dev) == -EIO);
    mock_alloc_root_rc = 0;
    mock_enum_ctrl_rc = 1;
    assert(kms_open_for_rm_device(0U, &dev) == -EIO);
    mock_enum_ctrl_rc = 0;

    /* Case 3: RM instance shifts between lookup and kms_open_device(): drops stale open and retries. */
    mock_att_count = 2;
    mock_att_ids[0] = 0x100U;
    mock_att_insts[0] = 0U;
    mock_att_ids[1] = 0xffff0000U;
    mock_att_insts[1] = 1U;
    mock_shift_on_open = true;
    mock_close_calls = 0;
    assert(kms_open_for_rm_device(0U, &dev) == 0 && dev != NULL && dev->gpu_id == 0xffff0000U);
    assert(mock_close_calls == 1);

    /* Case 4: Registry [0x100, 0xffff0000], only 0xffff0000 -> 0 attached: rm_device_id=1 -> -ENODEV. */
    mock_att_count = 1;
    mock_att_ids[0] = 0xffff0000U;
    mock_att_insts[0] = 0U;
    dev = &mock_dev_slots[0];
    assert(kms_open_for_rm_device(0U, &dev) == 0 && dev != NULL && dev->gpu_id == 0xffff0000U);
    assert(kms_open_for_rm_device(1U, &dev) == -ENODEV && dev == NULL);

    /* Case 5: Registry [0x100], 0 attached in RM: rm_device_id=0 opens 0x100 / propagates -EBUSY;
     * rm_device_id=1 uses synthetic 0 only when virtual_display=true. */
    mock_reg_count = 1;
    mock_reg_ids[0] = 0x100U;
    mock_att_count = 0;
    assert(kms_open_for_rm_device(0U, &dev) == 0 && dev != NULL && dev->gpu_id == 0x100U);
    mock_open_rc = -EBUSY;
    assert(kms_open_for_rm_device(0U, &dev) == -EBUSY);
    mock_open_rc = 0;
    virtual_display = true;
    assert(kms_open_for_rm_device(1U, &dev) == 0 && dev != NULL && dev->gpu_id == 0U);
    virtual_display = false;
    dev = &mock_dev_slots[0];
    assert(kms_open_for_rm_device(1U, &dev) == 0 && dev == NULL);
    assert(mock_alloc_root_calls == mock_free_calls);
    return 0;
}}
"""
        with tempfile.TemporaryDirectory() as tmp:
            probe = Path(tmp) / "rm_inst_probe"
            subprocess.run(
                ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-x", "c", "-", "-o", str(probe)],
                input=harness,
                text=True,
                check=True,
            )
            subprocess.run([str(probe)], check=True, timeout=15)


if __name__ == "__main__":
    unittest.main()
