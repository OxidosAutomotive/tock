// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright Tock Contributors 2026.

//! Interfaces for HMAC algorithms performing calculations in one run.

use crate::{ErrorCode, hil::crypto::ReadByte, hil::crypto::digest::DigestAlgorithm};

/// A driver-provided destination for HMAC key and message bytes.
pub trait HmacSink {
    /// Absorb a prefix of `data`.
    ///
    /// The sink consumes bytes from the start of `data`, up to the space it has available, and
    /// returns the number of bytes consumed. The returned value is never greater than
    /// `data.len()`. It may be smaller, in which case the remaining bytes were not taken and must
    /// be supplied again in a later callback.
    fn absorb<B: ReadByte>(&self, data: &[B]) -> usize;
}

/// Computes an HMAC using digest algorithm `A`.
pub trait Hmac<A: DigestAlgorithm> {
    /// The sink type passed to the client's data callbacks.
    type Sink: HmacSink;

    /// Maximum number of keys can be read per operation.
    const NUM_KEY_READS: usize;

    /// Start an HMAC operation with a `key_len`-byte key over `data_len` bytes of message input.
    fn authorize(&self, data_len: usize, key_len: usize) -> Result<(), ErrorCode>;

    /// Set the client that will receive callbacks for HMAC operations.
    fn set_client(&self, client: &'static dyn HmacClient<A, Self::Sink>);
}

/// Client callbacks for [`Hmac`] operations.
pub trait HmacClient<A: DigestAlgorithm, S: HmacSink> {
    /// Supply message bytes to authenticate.
    ///
    /// The client passes the unconsumed bytes of the message to `sink`, which absorbs a portion of the slice
    /// and return the number of bytes consumed. A driver may issue this callback multiple times,
    /// but each destination must fit within the remaining input. The total number of bytes consumed
    /// must equal the `len` passed to [`Digest::digest`].
    /// Follow the [crypto data movement contract](super#callback-oriented-data-movement):
    /// return between one byte and `input.len()` bytes for each nonempty request. A zero or
    /// oversized count terminates the operation with [`ErrorCode::SIZE`]. Empty messages do
    /// not cause input callbacks.
    fn read_input(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Supply the HMAC key.
    fn read_key(&self, sink: &S) -> Result<usize, ErrorCode>;

    /// Return the computed HMAC.
    ///
    /// The driver must call this exactly once, after it has taken all input and before signaling
    /// successful completion. The client calls `fill` exactly once with the storage that receives
    /// the digest of all input bytes. `fill` overwrites all of it.
    fn write_digest(&self, output: &A::Output) -> Result<(), ErrorCode>;

    /// Signal completion of an HMAC operation.
    ///
    /// This callback occurs exactly once after a request accepted by [`Digest::digest`]. If a data
    /// callback returns an error, the driver must immediately abort the operation and report that
    /// error through `result`.
    fn authorization_done(&self, result: Result<(), ErrorCode>);
}
