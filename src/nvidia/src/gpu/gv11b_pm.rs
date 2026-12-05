//! Pure `#![no_std]` Tegra194 `GV11B` runtime power-management (railgate /
//! resume re-init ordering) and fault-recovery state machine.
//!
//! This module touches no registers. GPU partition power is platform-owned on
//! Xavier (BPMP, see `gv11b_dvfs`), and no railgate register sequence is
//! present in-repo, so none is encoded here. The machine only decides:
//!
//! - which `gv11b_bringup::ORDERED_STAGES` entries run, in order, after power
//!   is restored (exactly the stages `gv11b_bringup::stage_action` marks
//!   `Run`; skipped stages stay skipped);
//! - how an error returned by a sibling `gv11b_*` module is recovered from.
//!
//! Recovery classes follow the contracts the sibling modules document:
//! `gv11b_acr::run_pmu_hs_acr` says `HaltTimeoutUnquiesced` and
//! `PostStartIoUnquiesced` leave PMU DMA unconfirmed, so buffers stay pinned
//! until a platform reset; every other ACR boot error has the PMU halted or
//! reset. Parse/validation errors are deterministic for the same inputs, so
//! retrying them cannot succeed.
//!
//! Evidence: `[A]` design over in-repo `gv11b_*` contracts only. No nvgpu
//! power sequence is transcribed and nothing here has run on GV11B silicon.

use super::gv11b_acr;
use super::gv11b_bringup::{stage_action, BringupError, Gv11bStage, StageAction, ORDERED_STAGES};
use super::gv11b_fb;
use nv_rs_abi::NvStatus;

/// Number of stages a power-on replays (`Run` entries of `ORDERED_STAGES`).
pub const RESUME_STAGE_COUNT: usize = count_run_stages();

const fn count_run_stages() -> usize {
    let mut i = 0;
    let mut n = 0;
    while i < ORDERED_STAGES.len() {
        if matches!(stage_action(ORDERED_STAGES[i]), StageAction::Run) {
            n += 1;
        }
        i += 1;
    }
    n
}

/// Index of the first `Run` stage at or after `from` in `ORDERED_STAGES`.
const fn next_run_index(from: usize) -> Option<usize> {
    let mut i = from;
    while i < ORDERED_STAGES.len() {
        if matches!(stage_action(ORDERED_STAGES[i]), StageAction::Run) {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// An error reported by a sibling `gv11b_*` stage or by runtime servicing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Bringup(BringupError),
    Fb(gv11b_fb::Error),
    Acr(gv11b_acr::Error),
    /// `gv11b_acr::read_wpr_info` exhausted its 16 index-echo polls; kept
    /// distinct from `Acr(Error::InvalidWpr)` so transient WPR read-poll
    /// exhaustion can replay (splitting `gv11b_acr::Error` itself waits for
    /// `#591` to merge to avoid a cross-PR conflict).
    WprReadTimeout,
    /// `gv11b_gr` returns raw `NvStatus` (PRI error, timeout, mailbox fail)
    /// without stopping FECS/GPCCS; the caller must confirm quiescence before
    /// a power-cycle replay is allowed.
    Gr {
        status: NvStatus,
        quiesced: bool,
    },
}

/// How a fault is recovered from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recovery {
    /// Engines are quiesced: power-cycle the partition and replay every stage.
    Replay,
    /// Engine or PMU DMA was not confirmed stopped: keep DMA buffers pinned
    /// until a platform reset; do not power-cycle or retry.
    PinUntilPlatformReset,
    /// Deterministic input/configuration error: retrying cannot succeed.
    Fatal,
}

/// Classifies a sibling-module error into a recovery class.
pub const fn classify(fault: Fault) -> Recovery {
    match fault {
        Fault::Bringup(_) => Recovery::Fatal,
        Fault::Fb(err) => classify_fb(err),
        Fault::Acr(err) => classify_acr(err),
        Fault::WprReadTimeout | Fault::Gr { quiesced: true, .. } => Recovery::Replay,
        Fault::Gr {
            quiesced: false, ..
        } => Recovery::PinUntilPlatformReset,
    }
}

const fn classify_fb(err: gv11b_fb::Error) -> Recovery {
    match err {
        gv11b_fb::Error::Io(_) | gv11b_fb::Error::Timeout => Recovery::Replay,
        gv11b_fb::Error::AddressRange
        | gv11b_fb::Error::Alignment
        | gv11b_fb::Error::VideoAperture => Recovery::Fatal,
    }
}

/// See `gv11b_acr::run_pmu_hs_acr` for the buffer-lifetime contract.
const fn classify_acr(err: gv11b_acr::Error) -> Recovery {
    use gv11b_acr::Error as E;
    match err {
        E::HaltTimeoutUnquiesced(_) | E::PostStartIoUnquiesced { .. } => {
            Recovery::PinUntilPlatformReset
        }
        E::Io(_) | E::ScrubTimeout | E::HaltTimeout | E::AcrFailed(_) => Recovery::Replay,
        E::Fw(_)
        | E::Truncated
        | E::InvalidBounds
        | E::InvalidWpr
        | E::DmaOutOfRange
        | E::BufferTooSmall
        | E::InvalidFalcons
        | E::ImemTooSmall
        | E::DmemTooSmall => Recovery::Fatal,
    }
}

/// Runtime PM state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmState {
    /// Partition unpowered; no GPU state survives. Initial state.
    Railgated,
    /// Replaying bring-up; `ORDERED_STAGES[next]` is the stage in flight.
    Booting { next: usize },
    /// Fully initialised and in use.
    Active,
    /// Idle and drained; may be railgated or reactivated.
    Idle,
    /// Waiting for platform executor to complete `PmAction::PowerOff`.
    PoweringOff,
    /// Waiting for platform executor to complete `PmAction::PowerCycle`.
    PowerCycling(Fault),
    /// Unquiesced engine or PMU DMA; only `PlatformResetDone` leaves this state.
    Pinned(Fault),
    /// Unrecoverable (fatal fault or retry budget spent).
    Failed(Fault),
}

/// Inputs to the state machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmEvent {
    PowerOn,
    StageDone(Gv11bStage),
    StageFailed(Gv11bStage, Fault),
    RuntimeFault(Fault),
    GoIdle,
    Busy,
    Railgate,
    /// Platform executor completed the pending `PowerOff` or power-off half of `PowerCycle`.
    PowerOffDone,
    /// Platform executor failed or aborted the pending `PowerOff` / `PowerCycle`.
    PowerOffFailed,
    PlatformResetDone,
}

/// What the caller must do next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmAction {
    /// Run this bring-up stage, then report `StageDone`/`StageFailed`.
    RunStage(Gv11bStage),
    /// Bring-up complete; the GPU is usable.
    Ready,
    /// Nothing to do.
    None,
    /// Remove partition power (railgate entry); report `PowerOffDone`/`PowerOffFailed`.
    PowerOff,
    /// Remove power, report `PowerOffDone`/`PowerOffFailed`, then send `PowerOn` to replay.
    PowerCycle,
    /// Keep DMA buffers pinned and request a platform reset.
    HoldPinned,
    /// Give up; report the fault.
    Abort(Fault),
}

/// Rejected event: not valid in the current state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InvalidTransition {
    pub state: PmState,
    pub event: PmEvent,
}

/// `GV11B` runtime PM and recovery state machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gv11bPm {
    state: PmState,
    retry_budget: u8,
    retries_left: u8,
}

impl Gv11bPm {
    /// Starts railgated, allowing `retry_budget` replays between successes.
    pub const fn new(retry_budget: u8) -> Self {
        Self {
            state: PmState::Railgated,
            retry_budget,
            retries_left: retry_budget,
        }
    }

    pub const fn state(&self) -> PmState {
        self.state
    }

    pub const fn retries_left(&self) -> u8 {
        self.retries_left
    }

    /// Applies `event` and returns the caller's next action. An invalid
    /// event leaves the state unchanged.
    pub fn step(&mut self, event: PmEvent) -> Result<PmAction, InvalidTransition> {
        let invalid = InvalidTransition {
            state: self.state,
            event,
        };
        match (self.state, event) {
            (PmState::Railgated, PmEvent::PowerOn) => Ok(self.boot_from(0)),
            (PmState::Booting { next }, PmEvent::StageDone(stage)) => {
                if ORDERED_STAGES[next] != stage {
                    return Err(invalid);
                }
                Ok(self.boot_from(next + 1))
            }
            (PmState::Booting { next }, PmEvent::StageFailed(stage, fault)) => {
                if ORDERED_STAGES[next] != stage {
                    return Err(invalid);
                }
                Ok(self.recover(fault))
            }
            (PmState::Active | PmState::Idle, PmEvent::RuntimeFault(fault)) => {
                Ok(self.recover(fault))
            }
            (PmState::Active, PmEvent::GoIdle) => self.enter(PmState::Idle, PmAction::None),
            (PmState::Idle, PmEvent::Busy) => self.enter(PmState::Active, PmAction::None),
            (PmState::Idle, PmEvent::Railgate) => {
                self.enter(PmState::PoweringOff, PmAction::PowerOff)
            }
            (PmState::PoweringOff, PmEvent::PowerOffDone) => {
                self.enter(PmState::Railgated, PmAction::None)
            }
            (PmState::PoweringOff, PmEvent::PowerOffFailed) => {
                self.enter(PmState::Idle, PmAction::None)
            }
            (PmState::PowerCycling(_), PmEvent::PowerOffDone) => {
                self.enter(PmState::Railgated, PmAction::None)
            }
            (PmState::PowerCycling(fault), PmEvent::PowerOffFailed) => {
                self.enter(PmState::Failed(fault), PmAction::Abort(fault))
            }
            (PmState::Pinned(_), PmEvent::PlatformResetDone) => {
                self.retries_left = self.retry_budget;
                self.enter(PmState::Railgated, PmAction::None)
            }
            _ => Err(invalid),
        }
    }

    fn enter(&mut self, state: PmState, action: PmAction) -> Result<PmAction, InvalidTransition> {
        self.state = state;
        Ok(action)
    }

    /// Advances to the next `Run` stage at or after `from`, or to `Active`.
    fn boot_from(&mut self, from: usize) -> PmAction {
        let Some(next) = next_run_index(from) else {
            self.state = PmState::Active;
            self.retries_left = self.retry_budget;
            return PmAction::Ready;
        };
        self.state = PmState::Booting { next };
        PmAction::RunStage(ORDERED_STAGES[next])
    }

    fn recover(&mut self, fault: Fault) -> PmAction {
        match classify(fault) {
            Recovery::PinUntilPlatformReset => {
                self.state = PmState::Pinned(fault);
                PmAction::HoldPinned
            }
            Recovery::Replay if self.retries_left > 0 => {
                self.retries_left -= 1;
                self.state = PmState::PowerCycling(fault);
                PmAction::PowerCycle
            }
            Recovery::Replay | Recovery::Fatal => {
                self.state = PmState::Failed(fault);
                PmAction::Abort(fault)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gpu::gv11b_acr::QuiesceFailure;

    const TIMEOUT: Fault = Fault::Fb(gv11b_fb::Error::Timeout);

    /// Drives a full boot, returning the stages requested in order.
    fn boot(pm: &mut Gv11bPm) -> [Option<Gv11bStage>; ORDERED_STAGES.len()] {
        let mut seen = [None; ORDERED_STAGES.len()];
        let mut action = pm.step(PmEvent::PowerOn).unwrap();
        let mut n = 0;
        while let PmAction::RunStage(stage) = action {
            seen[n] = Some(stage);
            n += 1;
            action = pm.step(PmEvent::StageDone(stage)).unwrap();
        }
        assert_eq!(action, PmAction::Ready);
        assert_eq!(pm.state(), PmState::Active);
        seen
    }

    #[test]
    fn resume_replays_exactly_the_run_stages() {
        let mut pm = Gv11bPm::new(1);
        let seen = boot(&mut pm);
        let mut expected = [None; ORDERED_STAGES.len()];
        let mut n = 0;
        for stage in ORDERED_STAGES {
            if stage_action(stage) == StageAction::Run {
                expected[n] = Some(stage);
                n += 1;
            }
        }
        assert_eq!(n, RESUME_STAGE_COUNT);
        assert_eq!(RESUME_STAGE_COUNT, 6);
        assert_eq!(seen, expected);
        assert!(!seen.contains(&Some(Gv11bStage::Sec2Bootstrap)));
    }

    #[test]
    fn idle_railgate_resume_cycle() {
        let mut pm = Gv11bPm::new(0);
        boot(&mut pm);
        assert_eq!(pm.step(PmEvent::GoIdle), Ok(PmAction::None));
        assert_eq!(pm.step(PmEvent::Busy), Ok(PmAction::None));
        assert_eq!(pm.step(PmEvent::GoIdle), Ok(PmAction::None));
        assert_eq!(pm.step(PmEvent::Railgate), Ok(PmAction::PowerOff));
        assert_eq!(pm.state(), PmState::PoweringOff);
        // PowerOn must wait until PowerOffDone completes the railgate.
        assert!(pm.step(PmEvent::PowerOn).is_err());
        assert_eq!(pm.step(PmEvent::PowerOffDone), Ok(PmAction::None));
        assert_eq!(pm.state(), PmState::Railgated);
        boot(&mut pm);
    }

    #[test]
    fn power_off_failure_preserves_recovery_boundaries() {
        let mut pm = Gv11bPm::new(1);
        boot(&mut pm);
        pm.step(PmEvent::GoIdle).unwrap();
        assert_eq!(pm.step(PmEvent::Railgate), Ok(PmAction::PowerOff));
        assert_eq!(pm.step(PmEvent::PowerOffFailed), Ok(PmAction::None));
        assert_eq!(pm.state(), PmState::Idle);
        assert!(pm.step(PmEvent::PowerOn).is_err());

        assert_eq!(
            pm.step(PmEvent::RuntimeFault(TIMEOUT)),
            Ok(PmAction::PowerCycle)
        );
        assert_eq!(pm.state(), PmState::PowerCycling(TIMEOUT));
        assert!(pm.step(PmEvent::PowerOn).is_err());
        assert_eq!(
            pm.step(PmEvent::PowerOffFailed),
            Ok(PmAction::Abort(TIMEOUT))
        );
        assert_eq!(pm.state(), PmState::Failed(TIMEOUT));
    }

    #[test]
    fn invalid_events_leave_state_unchanged() {
        let mut pm = Gv11bPm::new(0);
        assert!(pm.step(PmEvent::Railgate).is_err());
        assert_eq!(
            pm.step(PmEvent::PowerOn),
            Ok(PmAction::RunStage(Gv11bStage::Identify))
        );
        let before = pm.state();
        let err = pm
            .step(PmEvent::StageDone(Gv11bStage::PlatformIrq))
            .unwrap_err();
        assert_eq!(err.state, before);
        assert_eq!(pm.state(), before);
        assert!(pm.step(PmEvent::Railgate).is_err());
    }

    #[test]
    fn active_cannot_railgate_without_idle() {
        let mut pm = Gv11bPm::new(0);
        boot(&mut pm);
        assert!(pm.step(PmEvent::Railgate).is_err());
        assert_eq!(pm.state(), PmState::Active);
    }

    #[test]
    fn transient_fault_power_cycles_until_budget_spent() {
        let mut pm = Gv11bPm::new(1);
        boot(&mut pm);
        assert_eq!(
            pm.step(PmEvent::RuntimeFault(TIMEOUT)),
            Ok(PmAction::PowerCycle)
        );
        assert_eq!(
            (pm.state(), pm.retries_left()),
            (PmState::PowerCycling(TIMEOUT), 0)
        );
        assert_eq!(pm.step(PmEvent::PowerOffDone), Ok(PmAction::None));
        assert_eq!(pm.state(), PmState::Railgated);
        pm.step(PmEvent::PowerOn).unwrap();
        assert_eq!(
            pm.step(PmEvent::StageFailed(Gv11bStage::Identify, TIMEOUT)),
            Ok(PmAction::Abort(TIMEOUT))
        );
        assert_eq!(pm.state(), PmState::Failed(TIMEOUT));
    }

    #[test]
    fn successful_boot_refills_retry_budget() {
        let mut pm = Gv11bPm::new(2);
        boot(&mut pm);
        pm.step(PmEvent::GoIdle).unwrap();
        assert_eq!(
            pm.step(PmEvent::RuntimeFault(TIMEOUT)),
            Ok(PmAction::PowerCycle)
        );
        assert_eq!(pm.retries_left(), 1);
        assert_eq!(pm.step(PmEvent::PowerOffDone), Ok(PmAction::None));
        boot(&mut pm);
        assert_eq!(pm.retries_left(), 2);
    }

    #[test]
    fn unquiesced_acr_pins_until_platform_reset() {
        let fault = Fault::Acr(gv11b_acr::Error::HaltTimeoutUnquiesced(
            QuiesceFailure::ResetNotAsserted(0),
        ));
        let mut pm = Gv11bPm::new(3);
        let mut action = pm.step(PmEvent::PowerOn).unwrap();
        while action != PmAction::RunStage(Gv11bStage::PmuAcrSysmemWpr) {
            let PmAction::RunStage(stage) = action else {
                panic!("boot ended early");
            };
            action = pm.step(PmEvent::StageDone(stage)).unwrap();
        }
        assert_eq!(
            pm.step(PmEvent::StageFailed(Gv11bStage::PmuAcrSysmemWpr, fault)),
            Ok(PmAction::HoldPinned)
        );
        assert_eq!(pm.state(), PmState::Pinned(fault));
        assert_eq!(pm.retries_left(), 3);
        assert!(pm.step(PmEvent::PowerOn).is_err());
        assert_eq!(pm.step(PmEvent::PlatformResetDone), Ok(PmAction::None));
        assert_eq!(pm.state(), PmState::Railgated);
        boot(&mut pm);
    }

    #[test]
    fn fatal_faults_abort_without_retry() {
        let fault = Fault::Bringup(BringupError::UnalignedWpr);
        let mut pm = Gv11bPm::new(5);
        pm.step(PmEvent::PowerOn).unwrap();
        assert_eq!(
            pm.step(PmEvent::StageFailed(Gv11bStage::Identify, fault)),
            Ok(PmAction::Abort(fault))
        );
        assert_eq!(pm.state(), PmState::Failed(fault));
        assert_eq!(pm.retries_left(), 5);
        assert!(pm.step(PmEvent::PowerOn).is_err());
    }

    #[test]
    fn classification_follows_sibling_contracts() {
        use gv11b_acr::Error as A;
        let io = crate::gpu::gr_golden::TIMEOUT;
        let quiesce = QuiesceFailure::Io(io);
        assert_eq!(
            classify(Fault::Acr(A::PostStartIoUnquiesced {
                cause: io,
                reset: quiesce,
            })),
            Recovery::PinUntilPlatformReset
        );
        for err in [A::Io(io), A::ScrubTimeout, A::HaltTimeout] {
            assert_eq!(classify(Fault::Acr(err)), Recovery::Replay);
        }
        for err in [
            A::Truncated,
            A::InvalidWpr,
            A::DmaOutOfRange,
            A::ImemTooSmall,
        ] {
            assert_eq!(classify(Fault::Acr(err)), Recovery::Fatal);
        }
        assert_eq!(
            classify(Fault::Fb(gv11b_fb::Error::Io(io))),
            Recovery::Replay
        );
        for err in [
            gv11b_fb::Error::AddressRange,
            gv11b_fb::Error::Alignment,
            gv11b_fb::Error::VideoAperture,
        ] {
            assert_eq!(classify(Fault::Fb(err)), Recovery::Fatal);
        }
        assert_eq!(classify(Fault::WprReadTimeout), Recovery::Replay);
        assert_eq!(
            classify(Fault::Gr {
                status: io,
                quiesced: true,
            }),
            Recovery::Replay
        );
        assert_eq!(
            classify(Fault::Gr {
                status: io,
                quiesced: false,
            }),
            Recovery::PinUntilPlatformReset
        );
        assert_eq!(
            classify(Fault::Bringup(BringupError::DmaOutOfRange)),
            Recovery::Fatal
        );
    }
}
