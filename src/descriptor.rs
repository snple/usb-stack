//! USB descriptor vocabulary shared by both directions of the stack.
//!
//! [`descriptor_type`] holds the `bDescriptorType` codes, [`class_code`] the
//! `bDeviceClass`/`bInterfaceClass` codes and the `cdc_*` modules the CDC
//! function descriptors. The device-side builder that writes descriptors into a
//! configuration buffer lives in [`crate::device::descriptor`].

// ─── Standard descriptor type codes ──────────────────────────────────────────

/// `bDescriptorType` values (USB 2.0 §9.4).
#[allow(missing_docs)]
pub mod descriptor_type {
    pub const DEVICE: u8 = 1;
    pub const CONFIGURATION: u8 = 2;
    pub const STRING: u8 = 3;
    pub const INTERFACE: u8 = 4;
    pub const ENDPOINT: u8 = 5;
    pub const DEVICE_QUALIFIER: u8 = 6;
    pub const OTHER_SPEED_CONFIGURATION: u8 = 7;
    pub const INTERFACE_ASSOCIATION: u8 = 11;
    /// Alias of [`INTERFACE_ASSOCIATION`].
    pub const IAD: u8 = INTERFACE_ASSOCIATION;
    pub const BOS: u8 = 15;
    pub const DEVICE_CAPABILITY: u8 = 16;
    /// Alias of [`DEVICE_CAPABILITY`].
    pub const CAPABILITY: u8 = DEVICE_CAPABILITY;
    /// Hub class descriptor, read with a class-specific `GET_DESCRIPTOR`.
    pub const HUB: u8 = 0x29;
}

/// Hub class constants (USB 2.0 §11.24).
pub mod hub {
    /// Port feature selectors, used with `SET_FEATURE` / `CLEAR_FEATURE`
    /// addressed to [`Recipient::Other`](crate::request::Recipient::Other).
    #[allow(missing_docs)]
    pub mod feature {
        pub const PORT_CONNECTION: u16 = 0;
        pub const PORT_ENABLE: u16 = 1;
        pub const PORT_SUSPEND: u16 = 2;
        pub const PORT_OVER_CURRENT: u16 = 3;
        pub const PORT_RESET: u16 = 4;
        pub const PORT_POWER: u16 = 8;
        pub const PORT_LOW_SPEED: u16 = 9;
        pub const C_PORT_CONNECTION: u16 = 16;
        pub const C_PORT_ENABLE: u16 = 17;
        pub const C_PORT_SUSPEND: u16 = 18;
        pub const C_PORT_OVER_CURRENT: u16 = 19;
        pub const C_PORT_RESET: u16 = 20;
        pub const PORT_TEST: u16 = 21;
        pub const PORT_INDICATOR: u16 = 22;
    }

    /// `wPortStatus` bits.
    #[allow(missing_docs)]
    pub mod port_status {
        pub const CONNECTION: u16 = 1 << 0;
        pub const ENABLE: u16 = 1 << 1;
        pub const SUSPEND: u16 = 1 << 2;
        pub const OVER_CURRENT: u16 = 1 << 3;
        pub const RESET: u16 = 1 << 4;
        pub const POWER: u16 = 1 << 8;
        pub const LOW_SPEED: u16 = 1 << 9;
        pub const HIGH_SPEED: u16 = 1 << 10;
        pub const TEST_MODE: u16 = 1 << 11;
        pub const INDICATOR: u16 = 1 << 12;
    }

    /// `wPortChange` bits.
    #[allow(missing_docs)]
    pub mod port_change {
        pub const CONNECTION: u16 = 1 << 0;
        pub const ENABLE: u16 = 1 << 1;
        pub const SUSPEND: u16 = 1 << 2;
        pub const OVER_CURRENT: u16 = 1 << 3;
        pub const RESET: u16 = 1 << 4;
    }

    /// `wHubCharacteristics` bits.
    #[allow(missing_docs)]
    pub mod characteristics {
        /// Logical power switching mode, `[1:0]`.
        pub const POWER_SWITCHING_MASK: u16 = 0x3;
        pub const POWER_SWITCHING_GANGED: u16 = 0;
        pub const POWER_SWITCHING_INDIVIDUAL: u16 = 1;
        pub const POWER_SWITCHING_NONE: u16 = 2;
        /// Over-current protection mode, `[4:3]`.
        pub const OVER_CURRENT_MASK: u16 = 0x3 << 3;
        pub const OVER_CURRENT_GLOBAL: u16 = 0;
        pub const OVER_CURRENT_INDIVIDUAL: u16 = 1;
        pub const OVER_CURRENT_NONE: u16 = 2;
        /// Transaction translator think time, `[6:5]`, in high-speed hubs.
        pub const TT_THINK_TIME_MASK: u16 = 0x3 << 5;
        pub const TT_THINK_TIME_SHIFT: u16 = 5;
        /// The hub has per-port status indicators.
        pub const PORT_INDICATORS: u16 = 1 << 7;
    }
}

/// USB language IDs (ISO 639).
pub mod lang_id {
    /// English (United States).
    pub const EN_US: u16 = 0x0409;
}

// ─── USB class / subclass / protocol constants ────────────────────────────────

/// USB class codes (`bDeviceClass` / `bInterfaceClass`).
#[allow(missing_docs)]
pub mod class_code {
    pub const CDC: u8 = 0x02;
    pub const CDC_DATA: u8 = 0x0A;
    pub const HID: u8 = 0x03;
    pub const HUB: u8 = 0x09;
    pub const MISC: u8 = 0xEF;
    pub const NONE: u8 = 0x00;
    /// Vendor-specific interface/device class.
    pub const VENDOR: u8 = 0xFF;
}

/// CDC interface subclasses (`bInterfaceSubClass`).
#[allow(missing_docs)]
pub mod cdc_subclass {
    pub const ACM: u8 = 0x02;
    /// Network Control Model.
    pub const NCM: u8 = 0x0D;
}

/// CDC interface protocols (`bInterfaceProtocol`).
#[allow(missing_docs)]
pub mod cdc_protocol {
    pub const AT_COMMANDS: u8 = 0x01;
    pub const NONE: u8 = 0x00;
    /// Data interface protocol: Network Transfer Block (CDC NCM).
    pub const NCM_DATA_NTB: u8 = 0x01;
}

/// CDC functional descriptors subtypes.
#[allow(missing_docs)]
pub mod cdc_descriptor {
    /// bDescriptorType for class-specific interface descriptors.
    pub const CS_INTERFACE: u8 = 0x24;
    pub const HEADER: u8 = 0x00;
    pub const CALL_MANAGEMENT: u8 = 0x01;
    pub const ACM: u8 = 0x02;
    pub const ABSTRACT_CONTROL_MANAGEMENT: u8 = 0x02;
    pub const UNION: u8 = 0x06;
    /// Ethernet Networking functional descriptor.
    pub const ETHERNET_NETWORKING: u8 = 0x0F;
    /// NCM functional descriptor.
    pub const NCM: u8 = 0x1A;
}
