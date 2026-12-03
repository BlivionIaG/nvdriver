//! Stack-bounded `#![no_std]` kernel FFI helpers for Tegra194 `GV11B` firmware
//! validation, unified-sysmem BAR2/FB/MMU setup, DVFS hwmon, PMU HS ACR, and GR deltas.
use core::{ffi::c_void, slice};
use nv_rs_abi::NvStatus;
use nv_rs_core::{
    gpu::{
        gr_golden, gr_netlist, gv11b_acr, gv11b_dvfs,
        gv11b_fb::{self, Gv11bFbSysmem},
        gv11b_fw, gv11b_gr, registers,
    },
    mmu::{bar2, ramin::Aperture},
};

const EINVAL: i32 = -22;
const EIO: i32 = -5;
const ETIMEDOUT: i32 = -110;
const GV11B_WPR_ALIGN: u64 = 128 * 1024;
const GV11B_DMA_LIMIT: u64 = 1u64 << 40;
const NETLIST_REGION_FECS_DATA: u32 = 0;
const NETLIST_REGION_FECS_INST: u32 = 1;
const NETLIST_REGION_GPCCS_DATA: u32 = 2;
const NETLIST_REGION_GPCCS_INST: u32 = 3;

type RegReadFn = unsafe extern "C" fn(*mut c_void, u32, *mut u32) -> i32;
type RegWriteFn = unsafe extern "C" fn(*mut c_void, u32, u32) -> i32;
type DelayUsFn = unsafe extern "C" fn(u32);

struct CbRegIo {
    ctx: *mut c_void,
    read_fn: RegReadFn,
    write_fn: RegWriteFn,
    delay_fn: Option<DelayUsFn>,
    last_err: i32,
}

impl CbRegIo {
    fn new(
        ctx: *mut c_void,
        read_fn: RegReadFn,
        write_fn: RegWriteFn,
        delay_fn: Option<DelayUsFn>,
    ) -> Self {
        Self {
            ctx,
            read_fn,
            write_fn,
            delay_fn,
            last_err: 0,
        }
    }
}

impl registers::RegisterIo for CbRegIo {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let mut val = 0u32;
        let rc = unsafe { (self.read_fn)(self.ctx, offset, &mut val) };
        if rc != 0 {
            self.last_err = rc;
            return Err(NvStatus(0xffff));
        }
        Ok(val)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        let rc = unsafe { (self.write_fn)(self.ctx, offset, value) };
        if rc != 0 {
            self.last_err = rc;
            return Err(NvStatus(0xffff));
        }
        Ok(())
    }
}

impl gr_golden::Io for CbRegIo {
    fn read32(&mut self, offset: u32) -> u32 {
        match <Self as registers::RegisterIo>::read32(self, offset) {
            Ok(v) => v,
            Err(_) => 0xbadf_ffff,
        }
    }

    fn write32(&mut self, offset: u32, value: u32) {
        let _ = <Self as registers::RegisterIo>::write32(self, offset, value);
    }

    fn delay_us(&mut self, microseconds: u32) {
        if let Some(delay) = self.delay_fn {
            unsafe { delay(microseconds) };
        }
    }
}

fn fb_err_to_errno(err: gv11b_fb::Error, io_err: i32) -> i32 {
    match err {
        gv11b_fb::Error::Timeout => ETIMEDOUT,
        gv11b_fb::Error::Io(_) => {
            if io_err < 0 {
                io_err
            } else {
                EIO
            }
        }
        gv11b_fb::Error::AddressRange
        | gv11b_fb::Error::Alignment
        | gv11b_fb::Error::VideoAperture => EINVAL,
    }
}

fn acr_err_to_errno(err: gv11b_acr::Error, io_err: i32) -> i32 {
    match err {
        gv11b_acr::Error::ScrubTimeout | gv11b_acr::Error::HaltTimeout => ETIMEDOUT,
        gv11b_acr::Error::Io(_) | gv11b_acr::Error::AcrFailed(_) => {
            if io_err < 0 {
                io_err
            } else {
                EIO
            }
        }
        _ => EINVAL,
    }
}

fn valid_opt_out<T>(out: *mut T) -> bool {
    out.is_null() || out.is_aligned()
}

unsafe fn byte_slice<'a>(bytes: *const u8, len: usize) -> Option<&'a [u8]> {
    if bytes.is_null() || len == 0 || len > isize::MAX as usize {
        return None;
    }
    Some(unsafe { slice::from_raw_parts(bytes, len) })
}

unsafe fn byte_slice_mut<'a>(bytes: *mut u8, len: usize) -> Option<&'a mut [u8]> {
    if bytes.is_null() || len == 0 || len > isize::MAX as usize {
        return None;
    }
    Some(unsafe { slice::from_raw_parts_mut(bytes, len) })
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_validate_acr(
    bytes: *const u8,
    len: usize,
    out_data_offset: *mut u32,
    out_data_size: *mut u32,
) -> i32 {
    if !valid_opt_out(out_data_offset) || !valid_opt_out(out_data_size) {
        return EINVAL;
    }
    let Some(data) = (unsafe { byte_slice(bytes, len) }) else {
        return EINVAL;
    };
    let Ok(hdr) = gv11b_fw::parse_acr_header(data) else {
        return EINVAL;
    };
    if !out_data_offset.is_null() {
        unsafe { out_data_offset.write(hdr.data_offset) };
    }
    if !out_data_size.is_null() {
        unsafe { out_data_size.write(hdr.data_size) };
    }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_validate_falcon_desc(
    bytes: *const u8,
    len: usize,
    out_imem_offset: *mut u32,
    out_entry: *mut u32,
) -> i32 {
    if !valid_opt_out(out_imem_offset) || !valid_opt_out(out_entry) {
        return EINVAL;
    }
    let Some(data) = (unsafe { byte_slice(bytes, len) }) else {
        return EINVAL;
    };
    let Ok(desc) = gv11b_fw::parse_falcon_desc(data) else {
        return EINVAL;
    };
    if !out_imem_offset.is_null() {
        unsafe { out_imem_offset.write(desc.imem_offset) };
    }
    if !out_entry.is_null() {
        unsafe { out_entry.write(desc.entry_point) };
    }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_validate_pmu_desc(
    bytes: *const u8,
    len: usize,
    image_len: usize,
    out_image_size: *mut u32,
) -> i32 {
    if !valid_opt_out(out_image_size) {
        return EINVAL;
    }
    let Some(data) = (unsafe { byte_slice(bytes, len) }) else {
        return EINVAL;
    };
    let Ok(desc) = gv11b_fw::parse_pmu_desc(data) else {
        return EINVAL;
    };
    let Some(min_img) = desc.required_image_bytes() else {
        return EINVAL;
    };
    if image_len < min_img || (image_len & 3) != 0 {
        return EINVAL;
    }
    if !out_image_size.is_null() {
        unsafe { out_image_size.write(desc.image_size) };
    }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_validate_netlist(
    bytes: *const u8,
    len: usize,
    out_regions: *mut u32,
) -> i32 {
    if !valid_opt_out(out_regions) {
        return EINVAL;
    }
    let Some(data) = (unsafe { byte_slice(bytes, len) }) else {
        return EINVAL;
    };
    let Ok(net) = gv11b_fw::parse_netlist(data) else {
        return EINVAL;
    };
    if !out_regions.is_null() {
        unsafe { out_regions.write(net.region_count()) };
    }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_encode_bar2_bind(inst_dma: u64, out_reg: *mut u32) -> i32 {
    if out_reg.is_null() || !out_reg.is_aligned() {
        return EINVAL;
    }
    let Ok(reg) = bar2::encode_gv11b_sysmem_bind(inst_dma) else {
        return EINVAL;
    };
    unsafe { out_reg.write(reg) };
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_dvfs_hwmon_sample(
    gpc_khz: u32,
    power_cap_mw: u32,
    out_gpc_mhz: *mut u32,
    out_cap_uw: *mut u64,
    out_tmax_mc: *mut i32,
    out_tcrit_mc: *mut i32,
    out_valid_mask: *mut u32,
) -> i32 {
    if !valid_opt_out(out_gpc_mhz)
        || !valid_opt_out(out_cap_uw)
        || !valid_opt_out(out_tmax_mc)
        || !valid_opt_out(out_tcrit_mc)
        || !valid_opt_out(out_valid_mask)
    {
        return EINVAL;
    }
    let gpc = (gpc_khz > 0).then_some(gpc_khz);
    let sample = gv11b_dvfs::build_gv11b_hwmon_sample(gpc, None, None, power_cap_mw);
    unsafe {
        if !out_gpc_mhz.is_null() {
            out_gpc_mhz.write(sample.gpc_mhz);
        }
        if !out_cap_uw.is_null() {
            out_cap_uw.write(sample.power_cap_uw);
        }
        if !out_tmax_mc.is_null() {
            out_tmax_mc.write(sample.temp_max_mc);
        }
        if !out_tcrit_mc.is_null() {
            out_tcrit_mc.write(sample.temp_crit_mc);
        }
        if !out_valid_mask.is_null() {
            out_valid_mask.write(sample.valid_mask);
        }
    }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_fb_bringup(
    ctx: *mut c_void,
    read_fn: Option<RegReadFn>,
    write_fn: Option<RegWriteFn>,
    flush_dma: u64,
    debug_wr_dma: u64,
    debug_rd_dma: u64,
    coherent: u8,
    priv_sec_en: u8,
) -> i32 {
    let (Some(rf), Some(wf)) = (read_fn, write_fn) else {
        return EINVAL;
    };
    let mut io = CbRegIo::new(ctx, rf, wf, None);
    if let Err(e) = gv11b_fb::privring_enumerate(&mut io, gv11b_fb::PRIVRING_POLLS) {
        return fb_err_to_errno(e, io.last_err);
    }
    let cfg = Gv11bFbSysmem {
        flush_phys: flush_dma,
        debug_wr_phys: debug_wr_dma,
        debug_rd_phys: debug_rd_dma,
        aperture: if coherent != 0 {
            Aperture::SystemCoherent
        } else {
            Aperture::SystemNoncoherent
        },
        priv_sec_en: priv_sec_en != 0,
    };
    if let Err(e) = gv11b_fb::fb_init_sysmem(&mut io, &cfg) {
        return fb_err_to_errno(e, io.last_err);
    }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_mmu_invalidate_pdb(
    ctx: *mut c_void,
    read_fn: Option<RegReadFn>,
    write_fn: Option<RegWriteFn>,
    pdb_dma: u64,
    coherent: u8,
) -> i32 {
    let (Some(rf), Some(wf)) = (read_fn, write_fn) else {
        return EINVAL;
    };
    let mut io = CbRegIo::new(ctx, rf, wf, None);
    let aperture = if coherent != 0 {
        Aperture::SystemCoherent
    } else {
        Aperture::SystemNoncoherent
    };
    match gv11b_fb::mmu_invalidate_pdb_sysmem(&mut io, pdb_dma, aperture, gv11b_fb::PRIVRING_POLLS) {
        Ok(()) => 0,
        Err(e) => fb_err_to_errno(e, io.last_err),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_acr_probe(
    ctx: *mut c_void,
    read_fn: Option<RegReadFn>,
    write_fn: Option<RegWriteFn>,
    out_priv_sec: *mut u8,
    out_sec_debug: *mut u8,
    out_wpr_start: *mut u64,
    out_wpr_end: *mut u64,
) -> i32 {
    if !valid_opt_out(out_wpr_start) || !valid_opt_out(out_wpr_end) {
        return EINVAL;
    }
    let (Some(rf), Some(wf)) = (read_fn, write_fn) else {
        return EINVAL;
    };
    let mut io = CbRegIo::new(ctx, rf, wf, None);
    let sec = match gv11b_acr::read_security_state(&mut io) {
        Ok(s) => s,
        Err(e) => return acr_err_to_errno(e, io.last_err),
    };
    unsafe {
        if !out_priv_sec.is_null() {
            out_priv_sec.write(u8::from(sec.priv_sec_en));
        }
        if !out_sec_debug.is_null() {
            out_sec_debug.write(u8::from(sec.debug_mode));
        }
    }
    let (wpr_start, wpr_end) = match gv11b_acr::read_wpr1_bounds(&mut io) {
        Ok(wpr) => (wpr.start, wpr.end),
        Err(gv11b_acr::Error::InvalidWpr | gv11b_acr::Error::DmaOutOfRange) => (0, 0),
        Err(e) => return acr_err_to_errno(e, io.last_err),
    };
    unsafe {
        if !out_wpr_start.is_null() {
            out_wpr_start.write(wpr_start);
        }
        if !out_wpr_end.is_null() {
            out_wpr_end.write(wpr_end);
        }
    }
    0
}

fn extract_ls_falcon<'a>(
    id: gv11b_acr::LsFalcon,
    fw_bytes: &'a [u8],
    sig_bytes: &'a [u8],
    net: &gr_netlist::Netlist<'a>,
    inst_id: u32,
    data_id: u32,
) -> Result<gv11b_acr::LsFalconFw<'a>, i32> {
    let desc = gv11b_fw::parse_falcon_desc(fw_bytes).map_err(|_| EINVAL)?;
    let bl_off = gv11b_fw::FALCON_CTXSW_DESC_HDR_BYTES
        .checked_add(desc.start_offset as usize)
        .ok_or(EINVAL)?;
    let bl_end = bl_off.checked_add(desc.size as usize).ok_or(EINVAL)?;
    let bootloader = fw_bytes.get(bl_off..bl_end).ok_or(EINVAL)?;
    let inst = net.get(inst_id).ok_or(EINVAL)?.bytes;
    let data = net.get(data_id).ok_or(EINVAL)?.bytes;
    Ok(gv11b_acr::LsFalconFw {
        id,
        desc,
        bootloader,
        inst,
        data,
        sig: sig_bytes,
    })
}

/// Composes the non-WPR LS falcon blob (`[GPCCS, FECS]`) directly into caller-owned DMA memory.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_compose_wpr_blob(
    fecs_bytes: *const u8,
    fecs_len: usize,
    fecs_sig_bytes: *const u8,
    fecs_sig_len: usize,
    gpccs_bytes: *const u8,
    gpccs_len: usize,
    gpccs_sig_bytes: *const u8,
    gpccs_sig_len: usize,
    netlist_bytes: *const u8,
    netlist_len: usize,
    wpr_start: u64,
    wpr_end: u64,
    out_blob: *mut u8,
    out_cap: usize,
    out_blob_size: *mut u32,
) -> i32 {
    if out_blob_size.is_null() || !out_blob_size.is_aligned() {
        return EINVAL;
    }
    let (Some(fecs_sl), Some(fecs_sig), Some(gpccs_sl), Some(gpccs_sig), Some(net_sl), Some(dst)) = (unsafe {
        byte_slice(fecs_bytes, fecs_len)
            .zip(byte_slice(fecs_sig_bytes, fecs_sig_len))
            .zip(byte_slice(gpccs_bytes, gpccs_len))
            .zip(byte_slice(gpccs_sig_bytes, gpccs_sig_len))
            .zip(byte_slice(netlist_bytes, netlist_len))
            .zip(byte_slice_mut(out_blob, out_cap))
            .map(|(((((a, b), c), d), e), f)| (a, b, c, d, e, f))
    }) else {
        return EINVAL;
    };
    let Ok(net) = gv11b_fw::parse_netlist(net_sl) else {
        return EINVAL;
    };
    let Ok(gpccs) = extract_ls_falcon(
        gv11b_acr::LsFalcon::Gpccs,
        gpccs_sl,
        gpccs_sig,
        &net,
        NETLIST_REGION_GPCCS_INST,
        NETLIST_REGION_GPCCS_DATA,
    ) else {
        return EINVAL;
    };
    let Ok(fecs) = extract_ls_falcon(
        gv11b_acr::LsFalcon::Fecs,
        fecs_sl,
        fecs_sig,
        &net,
        NETLIST_REGION_FECS_INST,
        NETLIST_REGION_FECS_DATA,
    ) else {
        return EINVAL;
    };
    let falcons = [gpccs, fecs];
    let wpr = gv11b_acr::Wpr1 {
        start: wpr_start,
        end: wpr_end,
    };
    let blob = match gv11b_acr::compose_wpr_blob(dst, &falcons, &wpr) {
        Ok(b) => b,
        Err(e) => return acr_err_to_errno(e, 0),
    };
    unsafe {
        out_blob_size.write(blob.size);
    }
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_acr_run_pmu(
    ctx: *mut c_void,
    read_fn: Option<RegReadFn>,
    write_fn: Option<RegWriteFn>,
    delay_us: Option<DelayUsFn>,
    acr_mut: *mut u8,
    acr_len: usize,
    wpr_start: u64,
    wpr_end: u64,
    inst_dma: u64,
    blob_dma: u64,
    blob_size: u32,
    coherent: u8,
    use_dbg: u8,
    out_mailbox0: *mut u32,
    out_mailbox1: *mut u32,
    out_bar0_err: *mut u32,
    out_ecc: *mut u32,
) -> i32 {
    if !valid_opt_out(out_mailbox0)
        || !valid_opt_out(out_mailbox1)
        || !valid_opt_out(out_bar0_err)
        || !valid_opt_out(out_ecc)
    {
        return EINVAL;
    }
    let (Some(rf), Some(wf), Some(df)) = (read_fn, write_fn, delay_us) else {
        return EINVAL;
    };
    if wpr_start == 0
        || wpr_start >= wpr_end
        || wpr_end > GV11B_DMA_LIMIT
        || ((wpr_start | wpr_end) & (GV11B_WPR_ALIGN - 1)) != 0
        || blob_size == 0
    {
        return EINVAL;
    }
    let Some(acr_slice) = (unsafe { byte_slice_mut(acr_mut, acr_len) }) else {
        return EINVAL;
    };
    let img = match gv11b_acr::parse_hs_acr_image(acr_slice) {
        Ok(v) => v,
        Err(e) => return acr_err_to_errno(e, 0),
    };
    let image = if use_dbg != 0 {
        gv11b_acr::AcrImage::Dbg
    } else {
        gv11b_acr::AcrImage::Prod
    };
    if let Err(e) = gv11b_acr::patch_acr_desc_v1(acr_slice, &img, blob_dma, blob_size) {
        return acr_err_to_errno(e, 0);
    }
    if let Err(e) = gv11b_acr::patch_hs_signature(acr_slice, &img, image) {
        return acr_err_to_errno(e, 0);
    }
    let inst = gv11b_acr::PmuInstBlock {
        phys: inst_dma,
        aperture: if coherent != 0 {
            gv11b_acr::SysAperture::SystemCoherent
        } else {
            gv11b_acr::SysAperture::SystemNoncoherent
        },
    };
    let mut io = CbRegIo::new(ctx, rf, wf, Some(df));
    let write_status = |st: gv11b_acr::AcrStatus| unsafe {
        if !out_mailbox0.is_null() {
            out_mailbox0.write(st.mailbox0);
        }
        if !out_mailbox1.is_null() {
            out_mailbox1.write(st.mailbox1);
        }
        if !out_bar0_err.is_null() {
            out_bar0_err.write(st.bar0_error);
        }
        if !out_ecc.is_null() {
            out_ecc.write(st.ecc_status);
        }
    };
    match gv11b_acr::run_pmu_hs_acr(&mut io, |us| unsafe { df(us) }, acr_slice, &img, image, &inst) {
        Ok(st) => {
            write_status(st);
            0
        }
        Err(gv11b_acr::Error::AcrFailed(st)) => {
            write_status(st);
            EIO
        }
        Err(e) => acr_err_to_errno(e, io.last_err),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nv_rs_gv11b_gr_bringup(
    ctx: *mut c_void,
    read_fn: Option<RegReadFn>,
    write_fn: Option<RegWriteFn>,
    delay_us: Option<DelayUsFn>,
    do_fecs_start: u8,
    do_ecc_scrub: u8,
    tpc_mask: u32,
    out_image_size: *mut u32,
    out_ecc_enabled: *mut u8,
    out_ecc_status: *mut u32,
) -> i32 {
    if !valid_opt_out(out_image_size) || !valid_opt_out(out_ecc_status) {
        return EINVAL;
    }
    let (Some(rf), Some(wf)) = (read_fn, write_fn) else {
        return EINVAL;
    };
    let mut io = CbRegIo::new(ctx, rf, wf, delay_us);
    if gv11b_gr::apply_gv11b_gr_deltas(&mut io) != NvStatus::OK || io.last_err != 0 {
        return if io.last_err < 0 { io.last_err } else { EIO };
    }
    let mut img_sz = 0u32;
    if do_fecs_start != 0 {
        match gv11b_gr::start_fecs_gpccs_and_handshake(&mut io) {
            Ok(sizes) => img_sz = sizes.image,
            Err(st) if st == gr_golden::TIMEOUT => return ETIMEDOUT,
            Err(_) => return if io.last_err < 0 { io.last_err } else { EIO },
        }
    }
    let ecc_en = match gv11b_gr::gv11b_ecc_enabled(&mut io) {
        Ok(v) => v,
        Err(_) => return if io.last_err < 0 { io.last_err } else { EIO },
    };
    if ecc_en && do_ecc_scrub != 0 {
        let mask = (tpc_mask & 0xf) as u8;
        match gv11b_gr::scrub_gv11b_ecc_if_enabled(&mut io, mask, &[]) {
            Ok(_) => {}
            Err(st) if st == gr_golden::TIMEOUT => return ETIMEDOUT,
            Err(_) => return if io.last_err < 0 { io.last_err } else { EIO },
        }
    }
    let ecc_status = match gv11b_gr::read_gv11b_ecc_status(&mut io) {
        Ok(v) => v,
        Err(_) => return if io.last_err < 0 { io.last_err } else { EIO },
    };
    unsafe {
        if !out_image_size.is_null() {
            out_image_size.write(img_sz);
        }
        if !out_ecc_enabled.is_null() {
            out_ecc_enabled.write(u8::from(ecc_en));
        }
        if !out_ecc_status.is_null() {
            for (idx, word) in ecc_status.into_iter().enumerate() {
                out_ecc_status.add(idx).write(word);
            }
        }
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::ptr;

    fn put_u32(buf: &mut [u8], offset: usize, value: u32) {
        buf[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }

    #[test]
    fn ffi_validates_acr_falcon_pmu_netlist_and_bar2() {
        let mut acr = [0u8; 24832];
        for (i, w) in [0x10de, 1, 0x6100, 0x100, 0x200, 0x5f00]
            .into_iter()
            .enumerate()
        {
            put_u32(&mut acr, i * 4, w);
        }
        let mut off = 0u32;
        let mut sz = 0u32;
        unsafe {
            assert_eq!(
                nv_rs_gv11b_validate_acr(acr.as_ptr(), acr.len(), &mut off, &mut sz),
                0
            );
            assert_eq!(off, 0x200);
            assert_eq!(sz, 0x5f00);
            assert_eq!(
                nv_rs_gv11b_validate_acr(ptr::null(), 24832, &mut off, &mut sz),
                EINVAL
            );
        }

        let mut fecs = [0u8; gv11b_fw::FALCON_CTXSW_DESC_FILE_BYTES];
        put_u32(&mut fecs, 0x04, 0x100);
        put_u32(&mut fecs, 0x08, 0x7e00);
        put_u32(&mut fecs, 0x0c, 0x7e00);
        let mut imem = 0u32;
        let mut entry = 0u32;
        unsafe {
            assert_eq!(
                nv_rs_gv11b_validate_falcon_desc(fecs.as_ptr(), fecs.len(), &mut imem, &mut entry),
                0
            );
            assert_eq!(imem, 0x7e00);
            assert_eq!(entry, 0x7e00);
            assert_eq!(
                nv_rs_gv11b_validate_falcon_desc(fecs.as_ptr(), 16, &mut imem, &mut entry),
                EINVAL
            );
        }

        let mut desc = [0u8; gv11b_fw::PMU_UCODE_DESC_BYTES];
        put_u32(&mut desc, 0x00, 0x290);
        put_u32(&mut desc, 0x04, 0x400);
        put_u32(&mut desc, 0x54, 0x100);
        put_u32(&mut desc, 0x58, 0x5e00);
        put_u32(&mut desc, 0x5c, 0x5e00);
        put_u32(&mut desc, 0x64, 0x400);
        let mut img_sz = 0u32;
        unsafe {
            assert_eq!(
                nv_rs_gv11b_validate_pmu_desc(desc.as_ptr(), desc.len(), 0x400, &mut img_sz),
                0
            );
            assert_eq!(img_sz, 0x400);
            assert_eq!(
                nv_rs_gv11b_validate_pmu_desc(desc.as_ptr(), desc.len(), 0x3fc, &mut img_sz),
                EINVAL
            );
        }

        let mut net = [0u8; 24];
        put_u32(&mut net, 4, 1);
        put_u32(&mut net, 8, 1);
        put_u32(&mut net, 12, 4);
        put_u32(&mut net, 16, 20);
        let mut regions = 0u32;
        unsafe {
            assert_eq!(
                nv_rs_gv11b_validate_netlist(net.as_ptr(), net.len(), &mut regions),
                0
            );
            assert_eq!(regions, 1);
        }

        let mut reg = 0u32;
        let mut aligned = [0u32; 2];
        unsafe {
            let bad = aligned.as_mut_ptr().cast::<u8>().add(1).cast::<u32>();
            assert_eq!(nv_rs_gv11b_encode_bar2_bind(0x8000_0000, &mut reg), 0);
            assert_eq!(reg, 0xe008_0000);
            assert_eq!(nv_rs_gv11b_encode_bar2_bind(0, &mut reg), EINVAL);
            assert_eq!(nv_rs_gv11b_encode_bar2_bind(1u64 << 40, &mut reg), EINVAL);
            assert_eq!(nv_rs_gv11b_encode_bar2_bind(0x8000_0000, ptr::null_mut()), EINVAL);
            assert_eq!(nv_rs_gv11b_encode_bar2_bind(0x8000_0000, bad), EINVAL);
            assert_eq!(nv_rs_gv11b_validate_acr(acr.as_ptr(), acr.len(), &mut off, bad), EINVAL);
            assert_eq!(
                nv_rs_gv11b_validate_acr(acr.as_ptr(), (isize::MAX as usize) + 1, &mut off, &mut img_sz),
                EINVAL
            );
            assert_eq!(nv_rs_gv11b_validate_falcon_desc(fecs.as_ptr(), fecs.len(), bad, &mut entry), EINVAL);
            assert_eq!(nv_rs_gv11b_validate_pmu_desc(desc.as_ptr(), desc.len(), 0x400, bad), EINVAL);
            assert_eq!(nv_rs_gv11b_validate_netlist(net.as_ptr(), net.len(), bad), EINVAL);
        }

        // Compose non-WPR LS blob with real-style netlist (odd instruction lengths) & [GPCCS, FECS] order.
        let mut fecs_sig = [0u8; 108];
        let mut gpccs_sig = [0u8; 108];
        fecs_sig[0..0x48].fill(0xa2);
        put_u32(&mut fecs_sig, 0x50, 1);
        gpccs_sig[0..0x48].fill(0xa3);
        put_u32(&mut gpccs_sig, 0x50, 1);

        let mut gpccs = [0u8; gv11b_fw::FALCON_CTXSW_DESC_FILE_BYTES];
        put_u32(&mut gpccs, 0x04, 0x100);
        put_u32(&mut gpccs, 0x08, 0x3400);
        put_u32(&mut gpccs, 0x0c, 0x3400);
        gpccs[16..16 + 0x100].fill(0x55);
        fecs[16..16 + 0x100].fill(0x66);

        // Header (8B) + 4 entries (48B) = 56B, then: id=0 (16B), id=1 (18B, mod4=2), id=2 (16B), id=3 (13B, mod4=1).
        let mut full_net = [0u8; 128];
        put_u32(&mut full_net, 4, 4);
        let entries = [(0u32, 16u32, 56u32), (1, 18, 72), (2, 16, 90), (3, 13, 106)];
        for (i, (id, sz, off)) in entries.into_iter().enumerate() {
            put_u32(&mut full_net, 8 + i * 12, id);
            put_u32(&mut full_net, 8 + i * 12 + 4, sz);
            put_u32(&mut full_net, 8 + i * 12 + 8, off);
        }
        full_net[56..72].fill(0x10);
        full_net[72..90].fill(0x11);
        full_net[90..106].fill(0x12);
        full_net[106..119].fill(0x13);

        let mut blob_out = [0u8; 16 * 1024];
        let mut blob_sz = 0u32;
        unsafe {
            assert_eq!(
                nv_rs_gv11b_compose_wpr_blob(
                    fecs.as_ptr(),
                    fecs.len(),
                    fecs_sig.as_ptr(),
                    fecs_sig.len(),
                    gpccs.as_ptr(),
                    gpccs.len(),
                    gpccs_sig.as_ptr(),
                    gpccs_sig.len(),
                    full_net.as_ptr(),
                    full_net.len(),
                    0xc980_0000,
                    0xc9a0_0000,
                    blob_out.as_mut_ptr(),
                    blob_out.len(),
                    &mut blob_sz,
                ),
                0
            );
            assert!(blob_sz > 0x2000 && (blob_sz as usize) <= blob_out.len());
            // First WPR header is GPCCS (3), second is FECS (2), third word is terminator (0xffff_ffff).
            assert_eq!(u32::from_le_bytes(blob_out[0..4].try_into().unwrap()), 3);
            assert_eq!(u32::from_le_bytes(blob_out[24..28].try_into().unwrap()), 2);
            assert_eq!(
                u32::from_le_bytes(blob_out[48..52].try_into().unwrap()),
                0xffff_ffff
            );
            assert_eq!(
                nv_rs_gv11b_compose_wpr_blob(
                    fecs.as_ptr(),
                    fecs.len(),
                    fecs_sig.as_ptr(),
                    fecs_sig.len(),
                    gpccs.as_ptr(),
                    gpccs.len(),
                    gpccs_sig.as_ptr(),
                    gpccs_sig.len(),
                    full_net.as_ptr(),
                    full_net.len(),
                    0,
                    0,
                    blob_out.as_mut_ptr(),
                    blob_out.len(),
                    &mut blob_sz,
                ),
                EINVAL
            );
        }
    }
}
