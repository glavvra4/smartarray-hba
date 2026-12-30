//! The spin-up of the SAS disks attached directly: each waits for NOTIFY (ENABLE SPINUP), and only a few start at once,
//! so that the power supply bears it.
//!
//! Source: `pem_ssu.c` of the stock firmware (`aap2.mem` `0x80339638..0x80339b48`). An expander does it for its disks
//! by itself, and a SATA disk spins up with its link.

use pm8011_pac::sas::PhyId;

use super::{SasTransport, index};
use crate::sas::phy::{SasHw, SpinupState};

/// The length of a window and the time between two NOTIFY to the same disk.
const SSU_INTERVAL_MS: u64 = 2000;
/// How many disks may start in one window.
const SSU_MAX_NEW_PER_WINDOW: u8 = 2;

impl<H: SasHw> SasTransport<'_, H> {
    /// Lets the disk of a PHY spin up, at once when the window has a place for it.
    pub(super) fn request_spinup(&mut self, phy: PhyId, now_ms: u64) {
        self.phys[index(phy)].ssu_state = SpinupState::Pending;
        self.drive_spinup(now_ms);
    }

    /// Sends NOTIFY again to the disks that have started (`aap2.mem` `0x803399c4..0x80339a1c`), then starts those that
    /// wait, as many as the window lets through. A window begins with the first start in it.
    pub(super) fn drive_spinup(&mut self, now_ms: u64) {
        let is_over = |since: Option<u64>| since.is_some_and(|since| now_ms.saturating_sub(since) >= SSU_INTERVAL_MS);
        if is_over(self.ssu_resend_ms) {
            self.ssu_resend_ms = None;
            for phy in PhyId::ALL {
                if self.phys[index(phy)].ssu_state == SpinupState::Active {
                    self.hw.send_notify_enable_spinup(phy);
                    self.ssu_resend_ms = Some(now_ms);
                }
            }
        }
        if is_over(self.ssu_window_start_ms) {
            (self.ssu_window_start_ms, self.ssu_started_in_window) = (None, 0);
        }
        for phy in PhyId::ALL {
            if self.ssu_started_in_window >= SSU_MAX_NEW_PER_WINDOW {
                return;
            }
            if self.phys[index(phy)].ssu_state != SpinupState::Pending {
                continue;
            }
            self.phys[index(phy)].ssu_state = SpinupState::Active;
            self.ssu_started_in_window += 1;
            self.ssu_window_start_ms.get_or_insert(now_ms);
            self.ssu_resend_ms.get_or_insert(now_ms);
            self.hw.send_notify_enable_spinup(phy);
            self.log_phy(phy, "SSU");
        }
    }
}
