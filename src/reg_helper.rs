//! Generic Registry Helper
//!
//! For implementing register maps for various I2C/SPI devices
//!
//!  For max 4 byte long registers
//!  Inteprets data though u32's
//!
//! Example:
//!
//! ```rust,ignore
//! use super::reg_helper::*;
//!
//! ...
//!
//! // General Flag Field ID
//! #[derive(Debug, PartialEq)]
//! pub enum FL {}
//!
//! pub const DEVID: Register<FL> = validated(Register {
//!     addr:   0x00,
//!     access: Mode::R,
//!     bytes:  1,
//!     order:  End::Little,
//!     fields: None,
//! });
//!
//! #[derive(Debug, PartialEq)]
//! pub enum FL_TA {
//!     SUPPRESS,
//!     TAP_X_EN,
//!     TAP_Y_EN,
//!     TAP_Z_EN,
//! }
//!
//! pub const TAP_AXES: Register<FL_TA> = validated(Register {
//!     addr:   0x2A,
//!     access: Mode::RW,
//!     bytes:  1,
//!     order:  End::Little,
//!     fields: Some(&[
//!         Field {
//!             id:     FL_TA::SUPPRESS,
//!             width:  1,
//!             offset: 3,
//!         },
//!         Field {
//!             id:     FL_TA::TAP_X_EN,
//!             width:  1,
//!             offset: 2,
//!         },
//!         Field {
//!             id:     FL_TA::TAP_Y_EN,
//!             width:  1,
//!             offset: 1,
//!         },
//!         Field {
//!             id:     FL_TA::TAP_Z_EN,
//!             width:  1,
//!             offset: 0,
//!         },
//!     ]),
//! });
//!
//! ...
//!
//! let dev_id = DEVID::read(&mut bus).unwrap();
//! let suppress = TAP_AXES.read_field(&mut bus, FL_TA::SUPPRESS).unwrap();;
//! TAP_AXES::write_field(&mut bus, FL_TA::TAP_X_EN, 0x1).unwrap();
//!  
//! ```

#![allow(non_camel_case_types)]

use core::fmt::{Debug, Display};
use core::result::Result;

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                             Globals
// —————————————————————————————————————————————————————————————————————————————————————————————————

const MAX_BYTES: u8 = 4;

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(C)]
pub enum End {
    Little,
    Big,
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(C)]
pub enum Mode {
    R,
    W,
    RW,
}

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                              Data
// —————————————————————————————————————————————————————————————————————————————————————————————————

/// Field definition for a partitioned register
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Field<ENUM> {
    pub id:     ENUM,
    pub width:  u8, // ie. 0b_0011_0000 has a width of 2
    pub offset: u8, // ie. 0b_0011_0000 has an offset of 4
}

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                            Register
// —————————————————————————————————————————————————————————————————————————————————————————————————

#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Register<ENUM: 'static + PartialEq> {
    pub addr:   u8,
    pub access: Mode,
    pub bytes:  u8,
    pub order:  End,
    pub fields: Option<&'static [Field<ENUM>]>,
}

impl<ENUM: PartialEq> Register<ENUM> {
    pub fn get_field_mask(&self, field_id: ENUM) -> Result<u32, ErrorReg<()>> {
        let fields = self.fields.ok_or(ErrorReg::NoFields)?;

        let field = fields
            .iter()
            .find(|f| f.id == field_id)
            .ok_or(ErrorReg::FieldNotFound)?;

        Ok(create_mask(field.width, field.offset))
    }
}

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                            Functions
// —————————————————————————————————————————————————————————————————————————————————————————————————

#[inline]
pub(crate) fn create_mask(width: u8, offset: u8) -> u32 {
    if width == 32 { u32::MAX } else { ((1u32 << width) - 1) << offset }
}

/// Static validation for the Registry definition at creation
pub const fn validated<ENUM: 'static + PartialEq>(reg: Register<ENUM>) -> Register<ENUM> {
    if reg.bytes == 0 || reg.bytes > MAX_BYTES {
        panic!("Register size must be 1 to 4 bytes");
    }

    let bits = (reg.bytes as u16) * 8;

    if let Some(list) = reg.fields {
        let mut i = 0;
        while i < list.len() {
            let f = &list[i]; // <-- use reference

            if f.width == 0 {
                panic!("Field width cannot be 0");
            }

            if (f.offset as u16) + (f.width as u16) > bits {
                panic!("Field exceeds register size");
            }

            // Check for field overlaps
            let mut j = 0;
            while j < list.len() {
                if i != j {
                    let other = &list[j];
                    let f_start = f.offset;
                    let f_end = f.offset + f.width - 1;
                    let o_start = other.offset;
                    let o_end = other.offset + other.width - 1;

                    if !(f_end < o_start || f_start > o_end) {
                        panic!("Fields overlap");
                    }
                }
                j += 1;
            }

            i += 1;
        }
    }

    reg
}

// —————————————————————————————————————————————————————————————————————————————————————————————————
//                                              Error
// —————————————————————————————————————————————————————————————————————————————————————————————————

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ErrorReg<BUS_ER: Debug> {
    ValueTooLarge,
    BufferOverrun,
    NoFields,
    ReadOnly,
    WriteOnly,
    ReqRW,
    WrongFieldDef,
    FieldNotFound,
    Bus(BUS_ER),
}

impl<BUS_ER: Debug> Display for ErrorReg<BUS_ER> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        match &self {
            ErrorReg::ValueTooLarge => write!(f, "field value too large"),
            ErrorReg::BufferOverrun => write!(f, "buffer overrun"),
            ErrorReg::NoFields => write!(f, "register has no fields"),
            ErrorReg::ReadOnly => write!(f, "read only register"),
            ErrorReg::WriteOnly => write!(f, "write only register"),
            ErrorReg::ReqRW => write!(f, "requires read write access"),
            ErrorReg::WrongFieldDef => write!(f, "wrong field definition"),
            ErrorReg::FieldNotFound => write!(f, "field not found"),
            ErrorReg::Bus(e) => Debug::fmt(e, f),
        }
    }
}

impl<BUS_ER: Debug> From<BUS_ER> for ErrorReg<BUS_ER> {
    fn from(error: BUS_ER) -> Self {
        ErrorReg::Bus(error)
    }
}
