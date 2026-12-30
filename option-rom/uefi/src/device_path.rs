//! UEFI Device Path helpers for appending a SCSI Messaging Device Path node to a controller path.
//!
//! Each discovered SATA or SAS disk is exposed as a child handle whose device path is the parent PCI controller's
//! device path followed by `MSG_SCSI_DP(pun = target_index, lun = 0)` and an End Entire node.

use crate::disk::MAX_DISKS;
use crate::efi::EfiDevicePathProtocol;

/// Messaging Device Path node type (`MESSAGING_DEVICE_PATH`).
pub const MESSAGING_DEVICE_PATH: u8 = 0x03;
/// SCSI Messaging Device Path subtype (`MSG_SCSI_DP`).
pub const MSG_SCSI_DP: u8 = 0x02;
/// Byte length of a SCSI Messaging Device Path node.
pub const SCSI_NODE_LEN: usize = 8;

/// End of Hardware Device Path node type (`END_DEVICE_PATH_TYPE`).
pub const END_DEVICE_PATH_TYPE: u8 = 0x7f;
/// End Instance of a Device Path subtype (`END_INSTANCE_DEVICE_PATH_SUBTYPE`).
pub const END_INSTANCE_DEVICE_PATH_SUBTYPE: u8 = 0x01;
/// End Entire Device Path subtype (`END_ENTIRE_DEVICE_PATH_SUBTYPE`).
pub const END_ENTIRE_DEVICE_PATH_SUBTYPE: u8 = 0xff;
/// Byte length of an End Device Path node.
pub const END_NODE_LEN: usize = 4;

/// Maximum byte length inspected when walking an untrusted UEFI parent device path.
pub const MAX_PARENT_DP_BYTES: usize = 4096;

/// Classification of a `RemainingDevicePath` passed to `DriverBinding.Supported()` or `Start()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RemainingPath {
    /// Null pointer: operate on all children of the controller.
    All,
    /// Points directly to an End-of-Device-Path node: start controller only, create no children.
    End,
    /// Points to a valid `MSG_SCSI_DP(pun, lun)` node addressing one controller target (`pun < MAX_DISKS`, `lun == 0`).
    Scsi {
        /// Target ID matching the controller target index (`0..MAX_DISKS`).
        pun: u16,
    },
}

/// Validates and classifies the first node of a raw `RemainingDevicePath` byte buffer.
///
/// Returns `None` if the node is truncated, malformed, not an End/SCSI node, or targets an unsupported PHY/LUN.
pub fn parse_remaining_path_bytes(raw: &[u8]) -> Option<RemainingPath> {
    if raw.len() < END_NODE_LEN {
        return None;
    }
    let node_type = raw[0];
    let sub_type = raw[1];
    let node_len = usize::from(u16::from_le_bytes([raw[2], raw[3]]));
    if node_len < END_NODE_LEN || node_len > raw.len() {
        return None;
    }
    if node_type == END_DEVICE_PATH_TYPE
        && (sub_type == END_ENTIRE_DEVICE_PATH_SUBTYPE || sub_type == END_INSTANCE_DEVICE_PATH_SUBTYPE)
    {
        return Some(RemainingPath::End);
    }
    if node_type == MESSAGING_DEVICE_PATH && sub_type == MSG_SCSI_DP && node_len == SCSI_NODE_LEN {
        let pun = u16::from_le_bytes([raw[4], raw[5]]);
        let lun = u16::from_le_bytes([raw[6], raw[7]]);
        if usize::from(pun) < MAX_DISKS && lun == 0 {
            return Some(RemainingPath::Scsi { pun });
        }
    }
    None
}

/// Validates and classifies a live UEFI `RemainingDevicePath` pointer.
///
/// # Safety
///
/// `dp` must be null or point to a valid UEFI `EFI_DEVICE_PATH_PROTOCOL` node in readable memory.
#[allow(unsafe_code)]
pub unsafe fn parse_remaining_path(dp: *const EfiDevicePathProtocol) -> Option<RemainingPath> {
    if dp.is_null() {
        return Some(RemainingPath::All);
    }
    let base = dp.cast::<u8>();
    // SAFETY: Caller guarantees `dp` points to at least a 4-byte UEFI device path header.
    let hdr = unsafe { core::slice::from_raw_parts(base, END_NODE_LEN) };
    let node_type = hdr[0];
    let sub_type = hdr[1];
    let node_len = usize::from(u16::from_le_bytes([hdr[2], hdr[3]]));
    if node_len < END_NODE_LEN {
        return None;
    }
    if node_type == END_DEVICE_PATH_TYPE
        && (sub_type == END_ENTIRE_DEVICE_PATH_SUBTYPE || sub_type == END_INSTANCE_DEVICE_PATH_SUBTYPE)
    {
        return Some(RemainingPath::End);
    }
    if node_type == MESSAGING_DEVICE_PATH && sub_type == MSG_SCSI_DP && node_len == SCSI_NODE_LEN {
        // SAFETY: `node_len == SCSI_NODE_LEN` confirms an 8-byte SCSI messaging node is readable.
        let full = unsafe { core::slice::from_raw_parts(base, SCSI_NODE_LEN) };
        return parse_remaining_path_bytes(full);
    }
    None
}

/// Builds an 8-byte `MSG_SCSI_DP` node for target ID `pun` and logical unit `lun`.
pub const fn build_scsi_node(pun: u16, lun: u16) -> [u8; SCSI_NODE_LEN] {
    let [len_lo, len_hi] = (SCSI_NODE_LEN as u16).to_le_bytes();
    let [pun_lo, pun_hi] = pun.to_le_bytes();
    let [lun_lo, lun_hi] = lun.to_le_bytes();
    [MESSAGING_DEVICE_PATH, MSG_SCSI_DP, len_lo, len_hi, pun_lo, pun_hi, lun_lo, lun_hi]
}

/// Builds a 4-byte `END_ENTIRE_DEVICE_PATH` node.
pub const fn end_node() -> [u8; END_NODE_LEN] {
    let [len_lo, len_hi] = (END_NODE_LEN as u16).to_le_bytes();
    [END_DEVICE_PATH_TYPE, END_ENTIRE_DEVICE_PATH_SUBTYPE, len_lo, len_hi]
}

/// Returns the byte length of all device path nodes before the End Entire node, or `None` if malformed.
pub fn prefix_len(raw: &[u8]) -> Option<usize> {
    let mut offset = 0usize;
    while offset.checked_add(END_NODE_LEN)? <= raw.len() {
        let node_type = raw[offset];
        let sub_type = raw[offset + 1];
        let node_len = usize::from(u16::from_le_bytes([raw[offset + 2], raw[offset + 3]]));
        if node_len < END_NODE_LEN {
            return None;
        }
        let next = offset.checked_add(node_len)?;
        if next > raw.len() {
            return None;
        }
        if node_type == END_DEVICE_PATH_TYPE && sub_type == END_ENTIRE_DEVICE_PATH_SUBTYPE {
            return Some(offset);
        }
        offset = next;
    }
    None
}

/// Returns the total byte length of a child device path formed by appending a SCSI node and End node.
pub fn child_path_len(parent_prefix_len: usize) -> Option<usize> {
    parent_prefix_len.checked_add(SCSI_NODE_LEN)?.checked_add(END_NODE_LEN)
}

/// Writes `parent_prefix` + `MSG_SCSI_DP(pun, lun)` + `END_ENTIRE` into `out` and returns the bytes written.
pub fn append_scsi_node(parent_prefix: &[u8], pun: u16, lun: u16, out: &mut [u8]) -> Option<usize> {
    let total = child_path_len(parent_prefix.len())?;
    if out.len() < total {
        return None;
    }
    out[..parent_prefix.len()].copy_from_slice(parent_prefix);
    let scsi_start = parent_prefix.len();
    out[scsi_start..scsi_start + SCSI_NODE_LEN].copy_from_slice(&build_scsi_node(pun, lun));
    let end_start = scsi_start + SCSI_NODE_LEN;
    out[end_start..end_start + END_NODE_LEN].copy_from_slice(&end_node());
    Some(total)
}

/// Measures the byte length of a live UEFI parent device path before its End Entire node.
///
/// # Safety
///
/// `dp` must be null or point to a valid, properly terminated UEFI `EFI_DEVICE_PATH_PROTOCOL` in readable memory.
#[allow(unsafe_code)]
pub unsafe fn measure_parent_prefix(dp: *const EfiDevicePathProtocol, max_bytes: usize) -> Option<usize> {
    if dp.is_null() {
        return None;
    }
    let base = dp.cast::<u8>();
    let mut offset = 0usize;
    while offset.checked_add(END_NODE_LEN)? <= max_bytes {
        // SAFETY: Caller guarantees `dp` points to a valid UEFI device path; each step validates node_len >= 4.
        let hdr = unsafe { core::slice::from_raw_parts(base.add(offset), END_NODE_LEN) };
        let node_type = hdr[0];
        let sub_type = hdr[1];
        let node_len = usize::from(u16::from_le_bytes([hdr[2], hdr[3]]));
        if node_len < END_NODE_LEN {
            return None;
        }
        let next = offset.checked_add(node_len)?;
        if next > max_bytes {
            return None;
        }
        if node_type == END_DEVICE_PATH_TYPE && sub_type == END_ENTIRE_DEVICE_PATH_SUBTYPE {
            return Some(offset);
        }
        offset = next;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scsi_node_encodes_type_subtype_length_pun_and_lun() {
        assert_eq!(build_scsi_node(3, 0), [0x03, 0x02, 0x08, 0x00, 0x03, 0x00, 0x00, 0x00]);
        assert_eq!(build_scsi_node(0x0102, 0x0304), [0x03, 0x02, 0x08, 0x00, 0x02, 0x01, 0x04, 0x03]);
        assert_eq!(end_node(), [0x7f, 0xff, 0x04, 0x00]);
    }

    #[test]
    fn prefix_len_walks_acpi_and_pci_nodes_to_end_entire() {
        // ACPI root bridge (12 B) + PCI device (6 B) + End Entire (4 B).
        let dp = [
            0x02, 0x01, 0x0c, 0x00, 0x41, 0xd0, 0x0a, 0x03, 0x00, 0x00, 0x00, 0x00, // ACPI
            0x01, 0x01, 0x06, 0x00, 0x00, 0x04, // PCI
            0x7f, 0xff, 0x04, 0x00, // End Entire
        ];
        assert_eq!(prefix_len(&dp), Some(18));

        let mut child = [0u8; 32];
        let written = append_scsi_node(&dp[..18], 5, 0, &mut child).unwrap();
        assert_eq!(written, 18 + 8 + 4);
        assert_eq!(prefix_len(&child[..written]), Some(26));
        assert_eq!(&child[18..26], &[0x03, 0x02, 0x08, 0x00, 0x05, 0x00, 0x00, 0x00]);
        assert_eq!(&child[26..30], &[0x7f, 0xff, 0x04, 0x00]);
    }

    #[test]
    fn malformed_or_truncated_device_paths_are_rejected() {
        assert_eq!(prefix_len(&[]), None);
        assert_eq!(prefix_len(&[0x01, 0x01, 0x02, 0x00]), None); // length < 4
        assert_eq!(prefix_len(&[0x01, 0x01, 0x10, 0x00, 0x00, 0x00]), None); // truncated
        assert_eq!(prefix_len(&[0x01, 0x01, 0x04, 0x00]), None); // missing End node
        let mut small = [0u8; 11];
        assert_eq!(append_scsi_node(&[], 0, 0, &mut small), None);
    }

    #[test]
    fn remaining_device_path_validation_accepts_end_and_valid_scsi_only() {
        assert_eq!(parse_remaining_path_bytes(&end_node()), Some(RemainingPath::End));
        assert_eq!(parse_remaining_path_bytes(&[0x7f, 0x01, 0x04, 0x00]), Some(RemainingPath::End));
        assert_eq!(parse_remaining_path_bytes(&build_scsi_node(0, 0)), Some(RemainingPath::Scsi { pun: 0 }));
        assert_eq!(parse_remaining_path_bytes(&build_scsi_node(7, 0)), Some(RemainingPath::Scsi { pun: 7 }));
        assert_eq!(parse_remaining_path_bytes(&build_scsi_node(8, 0)), Some(RemainingPath::Scsi { pun: 8 }));
        assert_eq!(parse_remaining_path_bytes(&build_scsi_node(12, 0)), Some(RemainingPath::Scsi { pun: 12 }));
        assert_eq!(
            parse_remaining_path_bytes(&build_scsi_node((MAX_DISKS - 1) as u16, 0)),
            Some(RemainingPath::Scsi { pun: (MAX_DISKS - 1) as u16 })
        );

        // Out-of-range target index (>= MAX_DISKS), non-zero LUN, wrong node type, wrong length, or truncated node.
        assert_eq!(parse_remaining_path_bytes(&build_scsi_node(MAX_DISKS as u16, 0)), None);
        assert_eq!(parse_remaining_path_bytes(&build_scsi_node(0, 1)), None);
        assert_eq!(parse_remaining_path_bytes(&[0x03, 0x12, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00]), None); // SATA DP
        assert_eq!(parse_remaining_path_bytes(&[0x03, 0x02, 0x06, 0x00, 0x00, 0x00]), None); // bad SCSI len
        assert_eq!(parse_remaining_path_bytes(&[0x01, 0x01, 0x06, 0x00, 0x00, 0x00]), None); // PCI node
        assert_eq!(parse_remaining_path_bytes(&[0x7f, 0xff, 0x02, 0x00]), None); // len < 4
        assert_eq!(parse_remaining_path_bytes(&[]), None);

        // Null pointer maps to All.
        #[allow(unsafe_code)]
        let null_res = unsafe { parse_remaining_path(core::ptr::null()) };
        assert_eq!(null_res, Some(RemainingPath::All));
    }
}
