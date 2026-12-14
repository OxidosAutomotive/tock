// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright OxidOS Automotive 2026

//! Interface for Math Operations on Elliptic Curves
//!
//! # Data format
//!
//! All integers (scalars, coordinates, moduli, operands and results) are
//! big-endian byte strings: the most significant byte is at index 0.
//! The same convention applies to data the driver reads from the client and
//! data it writes back.
//!
//! Field elements and scalars are fixed-width: exactly `P_SIZE` bytes,
//! left-padded with zeros. Leading zero bytes must not be stripped.
//!
//! Elliptic curve points, both input and result, are uncompressed and
//! streamed as a single sequence of `2 * P_SIZE` bytes, `x || y`: the x
//! coordinate in the first `P_SIZE` bytes, followed by the y coordinate.

use crate::ErrorCode;
use crate::hil::crypto::ecc::ecc_constants::Curve;
use crate::processbuffer::{ReadByte, WriteByte};

pub trait EccSink {
    fn read<B: ReadByte>(&self, data: &[B]) -> usize;

    fn write<D: WriteByte>(&self, dest: &[D]) -> usize;
}

/// Client callbacks for [`EccCrypto`] and [`VerifyEccPoint`] operations.
///
/// `S` is the driver's [`EccCrypto::Sink`].
pub trait EccClient<const P_SIZE: usize, C: Curve<P_SIZE>, S: EccSink> {
    /// Supply the scalar for [`EccCrypto::scalar_multiplication`].
    ///
    /// The client passes the unconsumed bytes of the scalar to `sink` and returns the count
    /// `sink` reports. A driver may issue this callback multiple times. The total number of
    /// bytes consumed must equal `P_SIZE`. Each call must consume between one byte and the
    /// number of bytes offered; a zero or oversized count terminates the operation with
    /// [`ErrorCode::SIZE`].
    fn read_scalar(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Supply the (first) input point, as `x || y`.
    ///
    /// Same rules as [`EccClient::read_scalar`], except that the total number of bytes
    /// consumed must equal `2 * P_SIZE`.
    fn read_point(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Supply the second input point for [`EccCrypto::point_addition`], as `x || y`.
    ///
    /// Same rules as [`EccClient::read_point`]. The driver may interleave calls to this
    /// callback with calls to [`EccClient::read_point`]; each stream is consumed in order.
    fn read_second_point(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Receive the next bytes of the resulting point, as `x || y`.
    ///
    /// The client passes its unfilled space for the point to `sink` and returns the count
    /// `sink` reports. Only called if the operation succeeded, after the driver has consumed
    /// all input. The driver may call this several times, with consecutive pieces of the
    /// result starting from the most significant byte of `x`; in total it delivers exactly
    /// `2 * P_SIZE` bytes before calling [`operation_done`](Self::operation_done) with
    /// `Ok(())`. Each call must take between one byte and the number of bytes remaining; a
    /// zero or oversized count terminates the operation with [`ErrorCode::SIZE`].
    fn write_point(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Signal completion of an elliptic curve operation.
    ///
    /// This callback occurs exactly once after a request accepted by [`EccCrypto`] or
    /// [`VerifyEccPoint`], after all data callbacks for that operation.
    ///
    /// `Ok(())` means any result has been delivered completely through
    /// [`write_point`](Self::write_point). On `Err`, any result bytes already delivered are
    /// invalid and must be discarded.
    ///
    /// If any data callback returns an error, the driver immediately aborts the operation,
    /// issues no further data callbacks for it, and passes that same error here.
    fn operation_done(&self, result: Result<(), ErrorCode>);
}

/// Elliptic curve point arithmetic on curve `C`.
pub trait EccCrypto<'a, const P_SIZE: usize, C: Curve<P_SIZE>> {
    /// The sink through which clients supply scalars and points.
    type Sink: EccSink;

    /// Set the client that will receive callbacks for operations.
    fn set_client(&self, client: &'a dyn EccClient<P_SIZE, C, Self::Sink>);

    /// Initiate a point addition operation.
    ///
    /// The operands are retrieved through [`EccClient::read_point`] and
    /// [`EccClient::read_second_point`]. The sum is returned through
    /// [`EccClient::write_point`], followed by exactly one [`EccClient::operation_done`]
    /// callback. Callbacks must not occur before this method returns.
    ///
    /// Returns [`ErrorCode::BUSY`] if an operation is already in progress, or
    /// [`ErrorCode::RESERVE`] if no client is registered. On `Ok(())`, a completion callback
    /// will occur. On `Err`, no callbacks will occur for this request.
    fn point_addition(&self) -> Result<(), ErrorCode>;

    /// Initiate a scalar multiplication operation.
    ///
    /// The operands are retrieved through [`EccClient::read_point`] and
    /// [`EccClient::read_scalar`]. The product is returned through
    /// [`EccClient::write_point`], followed by exactly one [`EccClient::operation_done`]
    /// callback. Callbacks must not occur before this method returns.
    ///
    /// Returns [`ErrorCode::BUSY`] if an operation is already in progress, or
    /// [`ErrorCode::RESERVE`] if no client is registered. On `Ok(())`, a completion callback
    /// will occur. On `Err`, no callbacks will occur for this request.
    fn scalar_multiplication(&self) -> Result<(), ErrorCode>;
}

/// Checks whether a point lies on curve `C`.
pub trait VerifyEccPoint<'a, const P_SIZE: usize, C: Curve<P_SIZE>>:
    EccCrypto<'a, P_SIZE, C>
{
    /// Initiate a point verification operation.
    ///
    /// The point is retrieved through [`EccClient::read_point`]. No output is written:
    /// [`EccClient::write_point`] is not called. The driver then issues exactly one
    /// [`EccClient::operation_done`] callback, with `Ok(())` if the point is on the curve
    /// or [`ErrorCode::INVAL`] if it is not. Callbacks must not occur before this method
    /// returns.
    ///
    /// Returns [`ErrorCode::BUSY`] if an operation is already in progress, or
    /// [`ErrorCode::RESERVE`] if no client is registered. On `Ok(())`, a completion callback
    /// will occur. On `Err`, no callbacks will occur for this request.
    fn verify_point(&self) -> Result<(), ErrorCode>;
}
