// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright OxidOS Automotive 2026.

//! Interface for hardware-accelerated modular arithmetic.
//!
//! Numbers are unsigned big-endian integers of exactly `modulus_len` bytes,
//! left-padded with zeros. The client supplies them through the [`MathClient`]
//! read callbacks and receives the result through [`MathClient::write_number`].
//!
//! | Operation      | Operands | Result            |
//! |----------------|----------|-------------------|
//! | Addition       | `a`, `b` | `(a + b) mod m`   |
//! | Subtraction    | `a`, `b` | `(a - b) mod m`   |
//! | Multiplication | `a`, `b` | `(a * b) mod m`   |
//! | Division       | `a`, `b` | `(a * b⁻¹) mod m` |
//! | Inverse        | `a`      | `a⁻¹ mod m`       |
//! | Modulo         | `a`      | `a mod m`         |
//!
//! Results are fully reduced. Except for modulo, operands must be less than
//! `m`. Drivers report a modulus they cannot use (for example an even one for
//! multiplication) with [`ErrorCode::INVAL`].
//!
//! The inverse exists only if `a` and `m` are coprime (`gcd(a, m) = 1`).
//! Clients must ensure this: drivers need not detect a missing inverse, and
//! the result is then unspecified. Drivers do report `a = 0` with
//! [`ErrorCode::INVAL`].

use crate::ErrorCode;
use crate::processbuffer::{ReadByte, WriteByte};

pub trait MathSink {
    fn read<B: ReadByte>(&self, data: &[B]) -> usize;

    fn write<D: WriteByte>(&self, dest: &[D]) -> usize;
}

/// Constructor for the addition operation of a driver-defined operation type.
///
/// The operation traits let generic code name an operation without knowing the
/// driver's operation type. A driver's type implements the traits for the
/// operations it supports.
pub trait OpAddition {
    fn addition() -> Self;
}

/// Constructor for the subtraction operation. See [`OpAddition`].
pub trait OpSubtraction {
    fn subtraction() -> Self;
}

/// Constructor for the multiplication operation. See [`OpAddition`].
pub trait OpMultiplication {
    fn multiplication() -> Self;
}

/// Constructor for the division operation. See [`OpAddition`].
pub trait OpDivision {
    fn division() -> Self;
}

/// Constructor for the inverse operation. See [`OpAddition`].
pub trait OpInverse {
    fn inverse() -> Self;
}

/// Constructor for the modulo (reduction) operation. See [`OpAddition`].
pub trait OpModulo {
    fn modulo() -> Self;
}

/// Client callbacks for [`ModularArithmetic`] operations.
///
/// `S` is the driver's [`ModularArithmetic::Sink`].
pub trait MathClient<Op, S: MathSink> {
    /// Supply the next bytes of the modulus `m`.
    ///
    /// The client passes the unconsumed bytes of the modulus to `sink` and
    /// returns the count `sink` reports. The driver may call this several
    /// times; in total it consumes exactly `modulus_len` bytes. Each call must
    /// consume between one byte and the number of bytes offered; a zero or
    /// oversized count terminates the operation with [`ErrorCode::SIZE`].
    fn read_modulus(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Supply the next bytes of the first operand `a`.
    ///
    /// Same rules as [`read_modulus`](Self::read_modulus).
    fn read_number(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Supply the next bytes of the second operand `b`.
    ///
    /// Only called for operations that take two operands. Same rules as
    /// [`read_modulus`](Self::read_modulus).
    fn read_second_number(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Receive the next bytes of the result.
    ///
    /// The client passes its unfilled space for the result to `sink` and
    /// returns the count `sink` reports. Only called if the computation
    /// succeeded, after the driver has consumed all input. The driver may call
    /// this several times, with consecutive pieces of the result starting from
    /// the most significant byte; in total it delivers exactly `modulus_len`
    /// bytes before calling
    /// [`computation_completed`](Self::computation_completed) with `Ok(())`.
    /// Each call must take between one byte and the number of bytes remaining;
    /// a zero or oversized count terminates the operation with
    /// [`ErrorCode::SIZE`].
    fn write_number(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Signal completion of an arithmetic operation.
    ///
    /// Called exactly once for each call to
    /// [`ModularArithmetic::start_computation`] that returned `Ok(())`, after
    /// all data callbacks for that operation.
    ///
    /// `Ok(())` means the complete result has been delivered through
    /// [`write_number`](Self::write_number). On `Err`, any result bytes already
    /// delivered are invalid and must be discarded.
    ///
    /// If any data callback returns an error, the driver immediately aborts the
    /// operation, issues no further data callbacks for it, and passes that same
    /// error here.
    fn computation_completed(&self, result: Result<(), ErrorCode>);
}

/// Hardware-accelerated modular arithmetic.
///
/// See the [module documentation](self) for the data format and operations.
pub trait ModularArithmetic<'a, Op> {
    /// The sink through which clients supply numbers.
    type Sink: MathSink;

    /// Set the client that will receive callbacks for operations.
    fn set_client(&self, client: &'a dyn MathClient<Op, Self::Sink>);

    /// Start an operation on numbers of `modulus_len` bytes.
    ///
    /// The modulus and operands are read through [`MathClient`] callbacks.
    /// Callbacks must not occur before this method returns.
    ///
    /// On `Ok(())`, exactly one [`MathClient::computation_completed`] callback
    /// follows. If the operation succeeds, the result is delivered first as
    /// exactly `modulus_len` bytes through [`MathClient::write_number`].
    ///
    /// # Errors
    ///
    /// - [`ErrorCode::BUSY`]: another operation is in progress.
    /// - [`ErrorCode::RESERVE`]: no client is registered.
    /// - [`ErrorCode::SIZE`]: `modulus_len` is zero or not supported by the
    ///   driver.
    /// - [`ErrorCode::NOSUPPORT`]: `operation` is not supported by the driver.
    ///
    /// On `Err`, no callbacks occur for this request.
    fn start_computation(&self, modulus_len: usize, operation: Op) -> Result<(), ErrorCode>;
}
