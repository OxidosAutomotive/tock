// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright OxidOS Automotive 2026.

use core::cell::Cell;

use kernel::ErrorCode;
use kernel::deferred_call::{DeferredCall, DeferredCallClient};
use kernel::hil::crypto::ecc::ecc_constants::{Curve, NistP256Constants, P_256_P_SIZE};
use kernel::hil::crypto::ecc::ecc_math::{EccClient, EccCrypto, EccSink, VerifyEccPoint};
use kernel::hil::crypto::modular_arithmetic::{MathClient, MathSink, ModularArithmetic};
use kernel::hil::public_key_crypto::rsa_math::{Client, RsaCryptoBase};
use kernel::processbuffer::{ReadByte, WriteBytes};
use kernel::utilities::StaticRef;
use kernel::utilities::cells::{OptionalCell, TakeCell};
use kernel::utilities::registers::FieldValue;
use kernel::utilities::registers::interfaces::{ReadWriteable, Readable, Writeable};

use crate::pkc::constants::{
    ARITH_OP1_IDX, ARITH_OP2_IDX, ARITH_RESULT_IDX, CLRFR, CR, ECC_A_ABS_IDX, ECC_A_SIGN_IDX,
    ECC_ADD_OUT_X_IDX, ECC_ADD_OUT_Y_IDX, ECC_ADD_P_IDX, ECC_ADD_PT1_X_IDX, ECC_ADD_PT1_Y_IDX,
    ECC_ADD_PT1_Z_IDX, ECC_ADD_PT2_X_IDX, ECC_ADD_PT2_Y_IDX, ECC_ADD_PT2_Z_IDX, ECC_B_IDX,
    ECC_MUL_IN_X_IDX, ECC_MUL_IN_Y_IDX, ECC_MUL_K_IDX, ECC_N_IDX, ECC_N_LEN_BITS_IDX,
    ECC_OUT_X_IDX, ECC_OUT_Y_IDX, ECC_P_IDX, ECC_P_LEN_BITS_IDX, ECC_P_R2_IDX, ECC_RESULT_OK,
    EXP_LEN_BITS_IDX, FPCHECK_RESULT_IDX, FPCHECK_X_IDX, FPCHECK_Y_IDX, INV_RED_MODULUS_IDX,
    MODEXP_BASE_IDX, MODEXP_EXPONENT_IDX, MODEXP_RESULT_IDX, MODULUS_IDX, MONT_R2_OUT_IDX,
    OPERAND_LEN_BITS_IDX, P256_R2_MOD_P, PkaRegisters, SR, SupportedOp,
};

/// Largest number the math interface accepts, in bytes.
///
/// The PKA handles operands of up to 4160 bits. 520 bytes plus the two zero
/// terminator words fit exactly in each arithmetic RAM slot (for example
/// `ARITH_OP2` at 0xC68 ends where `ARITH_RESULT` at 0xE78 begins).
const MATH_MAX_LEN: usize = 520;

/// A P-256 coordinate or scalar, big-endian.
type P256Bytes = [u8; P_256_P_SIZE];

/// The ECC client type this driver serves.
type P256Client<'a> = dyn EccClient<P_256_P_SIZE, NistP256Constants, Pka<'a>> + 'a;

/// The math client type this driver serves.
type PkaMathClient<'a> = dyn MathClient<SupportedOp, Pka<'a>> + 'a;

#[derive(Copy, Clone, Debug, PartialEq)]
enum State {
    Idle,
    Rsa,
    ScalarMul,
    PointAddition,
    ProjToAffinePass1,
    ProjToAffinePass2,
    ProjToAffinePass3,
    VerifyPoint,
    MathAddition,
    MathSubtraction,
    MathInvert,
    MathComputeR2,
    MathComputeAR,
    MathComputeAB,
    MathModulus,
}

/// Which data to move with a client, and through which callback.
#[derive(Copy, Clone)]
enum Transfer {
    /// [`MathClient::read_modulus`]
    Modulus,
    /// [`MathClient::read_number`]
    First,
    /// [`MathClient::read_second_number`]
    Second,
    /// [`MathClient::write_number`]
    Result,
    /// [`EccClient::read_scalar`]
    Scalar,
    /// [`EccClient::read_point`]
    Point,
    /// [`EccClient::read_second_point`]
    SecondPoint,
    /// [`EccClient::write_point`]
    ResultPoint,
}

impl Transfer {
    /// Whether data goes from the driver to the client.
    fn is_output(self) -> bool {
        matches!(self, Transfer::Result | Transfer::ResultPoint)
    }
}

/// Which RAM the sink moves bytes to or from.
///
/// The data is split evenly over the first `slot_count` entries of `slots`,
/// each a RAM slot holding a `len`-byte big-endian number. `pos` counts the
/// bytes moved so far. `output` selects the direction: only `squeeze` moves
/// output, only `absorb` moves input. When nothing is being moved, `total()`
/// is zero and the sink moves nothing.
#[derive(Copy, Clone)]
struct Stream {
    slots: [usize; 2],
    slot_count: usize,
    len: usize,
    pos: usize,
    output: bool,
}

impl Stream {
    const IDLE: Stream = Stream {
        slots: [0; 2],
        slot_count: 0,
        len: 0,
        pos: 0,
        output: false,
    };

    fn total(&self) -> usize {
        self.slot_count * self.len
    }

    /// Bytes left to move in the direction `output` selects.
    fn remaining(&self, output: bool) -> usize {
        if self.output == output {
            self.total() - self.pos
        } else {
            0
        }
    }

    /// RAM word holding the byte at `pos`, and that byte's bit offset in it.
    fn locate(&self) -> (usize, usize) {
        let sig = self.len - 1 - self.pos % self.len;
        (self.slots[self.pos / self.len] + sig / 4, 8 * (sig % 4))
    }
}

pub struct Pka<'a> {
    registers: StaticRef<PkaRegisters>,
    deferred_call: DeferredCall,

    rsa_client: OptionalCell<&'a dyn Client<'a>>,
    ecc_client: OptionalCell<&'a P256Client<'a>>,
    math_client: OptionalCell<&'a PkaMathClient<'a>>,

    modulus: OptionalCell<&'static [u8]>,
    exponent: OptionalCell<&'static [u8]>,

    message: TakeCell<'static, [u8]>,
    result: TakeCell<'static, [u8]>,

    math_len: Cell<usize>,
    /// RAM the data currently moving with a client goes to or comes from.
    stream: Cell<Stream>,
    /// x coordinate of a point addition, kept between projective-to-affine passes.
    ecc_x: Cell<P256Bytes>,

    state: Cell<State>,
}

impl<'a> Pka<'a> {
    pub fn new(registers: StaticRef<PkaRegisters>) -> Pka<'a> {
        Pka {
            registers,
            deferred_call: DeferredCall::new(),

            rsa_client: OptionalCell::empty(),
            ecc_client: OptionalCell::empty(),
            math_client: OptionalCell::empty(),

            modulus: OptionalCell::empty(),
            exponent: OptionalCell::empty(),

            message: TakeCell::empty(),
            result: TakeCell::empty(),

            math_len: Cell::new(0),
            stream: Cell::new(Stream::IDLE),
            ecc_x: Cell::new([0; P_256_P_SIZE]),

            state: Cell::new(State::Idle),
        }
    }

    fn write_slice(&self, idx: usize, data: &[u8]) {
        for (i, chunk) in data.rchunks(4).enumerate() {
            let Some(cell) = self.registers.ram.get(idx + i) else {
                break;
            };
            let mut word = [0u8; 4];
            word[4 - chunk.len()..].copy_from_slice(chunk);
            cell.set(u32::from_be_bytes(word));
        }
    }

    fn read_slice(&self, idx: usize, buffer: &mut [u8]) {
        for (i, chunk) in buffer.rchunks_mut(4).enumerate() {
            let Some(cell) = self.registers.ram.get(idx + i) else {
                break;
            };
            let bytes = cell.get().to_be_bytes();
            chunk.copy_from_slice(&bytes[4 - chunk.len()..]);
        }
    }

    fn set_len(&self, idx: usize, value: u32) {
        self.registers.ram[idx].set(value);
        self.registers.ram[idx + 1].set(0);
    }

    fn clear_ram(&self) {
        for cell in self.registers.ram.iter() {
            cell.set(0);
        }
    }

    fn wait_init_ok(&self) {
        while !self.registers.sr.is_set(SR::INITOK) {}
    }

    fn enable_peripheral(&self) -> Result<(), ErrorCode> {
        // The state check also covers the window between accepting a request
        // and starting the hardware (the deferred call), when SR::BUSY is clear.
        if self.state.get() != State::Idle || self.registers.sr.is_set(SR::BUSY) {
            return Err(ErrorCode::BUSY);
        }
        self.registers.cr.modify(CR::EN::SET);
        self.wait_init_ok();
        // Every operation starts from zeroed RAM. Slots are shared between
        // modes, and the PKA reads the zero words after each operand, so
        // leftovers from an earlier (possibly longer) number would corrupt
        // the operands written by `write_slice`, which writes no terminators.
        self.clear_ram();
        Ok(())
    }

    fn start_operation(&self, mode: FieldValue<u32, CR::Register>) {
        self.registers.cr.modify(
            mode + CR::PROCENDIE::SET
                + CR::ADDERRIE::SET
                + CR::RAMERRIE::SET
                + CR::OPERRIE::SET
                + CR::EN::SET,
        );
        self.registers.cr.modify(CR::START::SET);
    }

    /// Starts `mode` if all inputs loaded, otherwise ends the operation with
    /// their error through `abort` (`math_done` or `ecc_done`).
    fn start_or_abort(
        &self,
        loaded: Result<(), ErrorCode>,
        mode: FieldValue<u32, CR::Register>,
        abort: fn(&Self, Result<(), ErrorCode>),
    ) {
        match loaded {
            Ok(()) => self.start_operation(mode),
            Err(e) => abort(self, Err(e)),
        }
    }

    // ---- Client data movement -----------------------------------------------
    //
    // PKA RAM holds numbers least significant word first, each word a native
    // u32. The HILs stream numbers big-endian, most significant byte first. A
    // byte at position `pos` of a `len`-byte number has significance
    // `s = len - 1 - pos`, so it lives in word `slot + s / 4` at bit offset
    // `8 * (s % 4)`. Bytes go straight between the client's buffers and PKA
    // RAM, in both directions, with no staging buffer, for any `len`.

    /// Zeroes the RAM slot for a `len`-byte number at `idx`, including the two
    /// zero words the PKA expects after every operand.
    fn clear_operand(&self, idx: usize, len: usize) {
        for cell in &self.registers.ram[idx..idx + len.div_ceil(4) + 2] {
            cell.set(0);
        }
    }

    /// ORs `bits` into a RAM word of a slot cleared by `clear_operand`.
    fn or_ram_word(&self, idx: usize, bits: u32) {
        let cell = &self.registers.ram[idx];
        cell.set(cell.get() | bits);
    }

    /// Calls the client callback for `transfer`, with this driver as the
    /// sink. Returns the byte count the client reports.
    fn request(&self, transfer: Transfer) -> Result<usize, ErrorCode> {
        match transfer {
            Transfer::Modulus | Transfer::First | Transfer::Second | Transfer::Result => {
                let client = self.math_client.get().ok_or(ErrorCode::FAIL)?;
                match transfer {
                    Transfer::Modulus => client.read_modulus(self),
                    Transfer::First => client.read_number(self),
                    Transfer::Second => client.read_second_number(self),
                    _ => client.write_number(self),
                }
            }
            Transfer::Scalar | Transfer::Point | Transfer::SecondPoint | Transfer::ResultPoint => {
                let client = self.ecc_client.get().ok_or(ErrorCode::FAIL)?;
                match transfer {
                    Transfer::Scalar => client.read_scalar(self),
                    Transfer::Point => client.read_point(self),
                    Transfer::SecondPoint => client.read_second_point(self),
                    _ => client.write_point(self),
                }
            }
        }
    }

    /// Writes a prefix of `data` into the RAM slots of the current input
    /// [`Stream`].
    ///
    /// Bytes are assembled into words, so each RAM word is read and written
    /// once per call rather than once per byte.
    fn absorb_input<B: ReadByte>(&self, data: &[B]) -> usize {
        let mut stream = self.stream.get();
        let n = data.len().min(stream.remaining(false));
        // (RAM word index, bits gathered for it so far)
        let mut pending: Option<(usize, u32)> = None;
        for byte in &data[..n] {
            let (word, shift) = stream.locate();
            let bits = u32::from(byte.read_byte()) << shift;
            pending = match pending {
                Some((w, acc)) if w == word => Some((w, acc | bits)),
                Some((w, acc)) => {
                    self.or_ram_word(w, acc);
                    Some((word, bits))
                }
                None => Some((word, bits)),
            };
            stream.pos += 1;
        }
        if let Some((w, acc)) = pending {
            self.or_ram_word(w, acc);
        }
        self.stream.set(stream);
        n
    }

    /// Fills a prefix of `dest` from the RAM slots of the current output
    /// [`Stream`].
    ///
    /// Each RAM word is read once per call rather than once per byte.
    fn squeeze_output<D: WriteBytes>(&self, mut dest: D) -> usize {
        let mut stream = self.stream.get();
        let n = dest.len().min(stream.remaining(true));
        // (RAM word index, its value)
        let mut cached: Option<(usize, u32)> = None;
        for i in 0..n {
            let (word, shift) = stream.locate();
            let value = match cached {
                Some((w, v)) if w == word => v,
                _ => {
                    let v = self.registers.ram[word].get();
                    cached = Some((word, v));
                    v
                }
            };
            dest.write_byte(i, (value >> shift) as u8);
            stream.pos += 1;
        }
        self.stream.set(stream);
        n
    }

    /// Moves one client input or output between the client and PKA RAM.
    ///
    /// The data is split evenly over `slots`, each holding a `len`-byte
    /// big-endian number: a scalar, math operand or math result uses one
    /// slot, a point `x || y` uses two. Input slots are cleared first.
    ///
    /// The client offers all of its remaining bytes or space, so a conforming
    /// client is usually served in one callback; the loop also accepts data
    /// split over several. A callback whose count is zero, or differs from
    /// what the sink moved, aborts with `SIZE`.
    fn transfer(&self, transfer: Transfer, slots: &[usize], len: usize) -> Result<(), ErrorCode> {
        let mut stream = Stream {
            slot_count: slots.len(),
            len,
            output: transfer.is_output(),
            ..Stream::IDLE
        };
        for (dst, &slot) in stream.slots.iter_mut().zip(slots) {
            if !stream.output {
                self.clear_operand(slot, len);
            }
            *dst = slot;
        }
        self.stream.set(stream);

        let result = loop {
            let before = self.stream.get().pos;
            if before == stream.total() {
                break Ok(());
            }
            match self.request(transfer) {
                Ok(n) if n != 0 && n == self.stream.get().pos - before => {}
                Ok(_) => break Err(ErrorCode::SIZE),
                Err(e) => break Err(e),
            }
        };
        self.stream.set(Stream::IDLE);
        result
    }

    // ---- Elliptic curves ----------------------------------------------------

    fn load_p256_parameters(&self) {
        let bits = (P_256_P_SIZE as u32) << 3;
        self.set_len(ECC_N_LEN_BITS_IDX, bits);
        self.set_len(ECC_P_LEN_BITS_IDX, bits);
        self.set_len(ECC_A_SIGN_IDX, 0);

        self.write_slice(ECC_A_ABS_IDX, &NistP256Constants::EQ_PARAMS.0);
        self.write_slice(ECC_B_IDX, &NistP256Constants::EQ_PARAMS.1);
        self.write_slice(ECC_N_IDX, &NistP256Constants::N);
        self.write_slice(ECC_P_R2_IDX, &P256_R2_MOD_P);
        self.write_slice(ECC_P_IDX, &NistP256Constants::P);
        self.write_slice(ECC_ADD_P_IDX, &NistP256Constants::P);
    }

    /// Streams a point (`x || y`) from the ECC client into two RAM slots.
    fn load_point(&self, input: Transfer, x_idx: usize, y_idx: usize) -> Result<(), ErrorCode> {
        self.transfer(input, &[x_idx, y_idx], P_256_P_SIZE)
    }

    /// Accepts an ECC request: inputs are read from the deferred call.
    fn ecc_start(&self, state: State) -> Result<(), ErrorCode> {
        if self.ecc_client.is_none() {
            return Err(ErrorCode::RESERVE);
        }
        self.enable_peripheral()?;
        self.state.set(state);
        self.load_p256_parameters();
        self.deferred_call.set();
        Ok(())
    }

    fn start_projective_to_affine(&self) {
        self.start_operation(CR::MODE::ECCProjectiveToAffine);
    }

    fn feed_affine_to_projective(&self) -> (P256Bytes, P256Bytes) {
        let mut x = [0u8; P_256_P_SIZE];
        let mut y = [0u8; P_256_P_SIZE];

        self.read_slice(ECC_OUT_X_IDX, &mut x);
        self.read_slice(ECC_OUT_Y_IDX, &mut y);
        self.write_slice(ECC_ADD_OUT_X_IDX, &x);
        self.write_slice(ECC_ADD_OUT_Y_IDX, &y);

        (x, y)
    }

    /// Streams the resulting point from `ECC_OUT_X || ECC_OUT_Y` to the ECC
    /// client through [`EccClient::write_point`].
    fn deliver_point(&self) -> Result<(), ErrorCode> {
        self.transfer(
            Transfer::ResultPoint,
            &[ECC_OUT_X_IDX, ECC_OUT_Y_IDX],
            P_256_P_SIZE,
        )
    }

    /// Ends the current ECC operation with exactly one completion callback.
    ///
    /// PKA RAM is wiped first: it holds the scalar, which may be secret.
    fn ecc_done(&self, result: Result<(), ErrorCode>) {
        self.clear_ram();
        self.state.set(State::Idle);
        self.ecc_client.map(|client| client.operation_done(result));
    }

    // ---- Modular arithmetic -------------------------------------------------

    /// Streams one math operand into the RAM slot at `idx`.
    fn load_operand(&self, idx: usize, input: Transfer) -> Result<(), ErrorCode> {
        self.transfer(input, &[idx], self.math_len.get())
    }

    /// Rejects an even modulus, which Montgomery multiplication cannot use.
    fn check_odd_modulus(&self) -> Result<(), ErrorCode> {
        // The least significant byte is in the lowest bits of the first word.
        if self.registers.ram[MODULUS_IDX].get() & 1 == 1 {
            Ok(())
        } else {
            Err(ErrorCode::INVAL)
        }
    }

    /// Copies a `math_len`-byte number between RAM slots and terminates it.
    fn copy_operand(&self, from: usize, to: usize) {
        let words = self.math_len.get().div_ceil(4);
        for i in 0..words {
            let word = self.registers.ram[from + i].get();
            self.registers.ram[to + i].set(word);
        }
        self.registers.ram[to + words].set(0);
        self.registers.ram[to + words + 1].set(0);
    }

    /// Streams the result from `ARITH_RESULT` to the math client through
    /// [`MathClient::write_number`].
    fn deliver_result(&self) -> Result<(), ErrorCode> {
        self.transfer(Transfer::Result, &[ARITH_RESULT_IDX], self.math_len.get())
    }

    /// Ends the current math operation with exactly one completion callback.
    ///
    /// PKA RAM is wiped first: operands and intermediates may be secret.
    fn math_done(&self, result: Result<(), ErrorCode>) {
        self.clear_ram();
        self.state.set(State::Idle);
        self.math_client
            .map(|client| client.computation_completed(result));
    }

    pub fn handle_interrupt(&self) {
        let sr = self.registers.sr.extract();
        let error = sr.is_set(SR::OPERRF) || sr.is_set(SR::ADDRERRF) || sr.is_set(SR::RAMERRF);
        let ended = sr.is_set(SR::PROCENDF);
        if sr.is_set(SR::OPERRF) {
            self.registers.clrfr.write(CLRFR::OPERRFC::SET);
        }
        if sr.is_set(SR::ADDRERRF) {
            self.registers.clrfr.write(CLRFR::ADDERRFC::SET);
        }
        if sr.is_set(SR::RAMERRF) {
            self.registers.clrfr.write(CLRFR::RAMERRFC::SET);
        }
        if ended {
            self.registers.clrfr.write(CLRFR::PROCENDFC::SET);
        }
        // No flag set: spurious interrupt. The operation (if any) is still
        // running, so leave it alone instead of failing it.
        if !ended && !error {
            return;
        }
        // An operation that raised an error flag failed, even if the PKA also
        // reports end of operation.
        let success = ended && !error;

        // In every arm that delivers a result, the state stays busy until
        // `ecc_done`/`math_done`, so a client that starts a new operation from
        // a data callback gets BUSY. The state is freed before the completion
        // callback, so a new operation can start from there.
        match self.state.get() {
            State::Idle => {}

            State::Rsa => {
                let modulus = self.modulus.take().unwrap();
                let exponent = self.exponent.take().unwrap();
                let message = self.message.take().unwrap();
                let result = self.result.take().unwrap();
                self.state.set(State::Idle);

                let outcome = if success {
                    self.read_slice(MODEXP_RESULT_IDX, result);
                    Ok(true)
                } else {
                    Err(ErrorCode::FAIL)
                };
                // The exponent may be a private key.
                self.clear_ram();
                self.rsa_client.map(|client| {
                    client.mod_exponent_done(outcome, message, modulus, exponent, result)
                });
            }

            State::ScalarMul => {
                let result = if success {
                    self.deliver_point()
                } else {
                    Err(ErrorCode::FAIL)
                };
                self.ecc_done(result);
            }

            State::PointAddition => {
                if !success {
                    self.ecc_done(Err(ErrorCode::FAIL));
                    return;
                }
                self.state.set(State::ProjToAffinePass1);
                self.start_projective_to_affine();
            }

            State::ProjToAffinePass1 => {
                if !success {
                    self.ecc_done(Err(ErrorCode::FAIL));
                    return;
                }
                self.state.set(State::ProjToAffinePass2);
                self.feed_affine_to_projective();
                self.start_projective_to_affine();
            }

            State::ProjToAffinePass2 => {
                if !success {
                    self.ecc_done(Err(ErrorCode::FAIL));
                    return;
                }
                self.state.set(State::ProjToAffinePass3);
                let (x_out, _) = self.feed_affine_to_projective();
                self.ecc_x.set(x_out);
                self.start_projective_to_affine();
            }

            State::ProjToAffinePass3 => {
                let result = if success {
                    // Pass 3 yields y; put back the x kept from pass 2 so the
                    // point streams from `ECC_OUT_X || ECC_OUT_Y`.
                    self.write_slice(ECC_OUT_X_IDX, &self.ecc_x.get());
                    self.deliver_point()
                } else {
                    Err(ErrorCode::FAIL)
                };
                self.ecc_done(result);
            }

            State::VerifyPoint => {
                let result = if !success {
                    Err(ErrorCode::FAIL)
                } else if self.registers.ram[FPCHECK_RESULT_IDX].get() == ECC_RESULT_OK {
                    Ok(())
                } else {
                    Err(ErrorCode::INVAL)
                };
                self.ecc_done(result);
            }

            State::MathAddition
            | State::MathSubtraction
            | State::MathModulus
            | State::MathInvert
            | State::MathComputeAB => {
                let result = if success {
                    self.deliver_result()
                } else {
                    Err(ErrorCode::FAIL)
                };
                self.math_done(result);
            }

            State::MathComputeR2 => {
                if !success {
                    self.math_done(Err(ErrorCode::FAIL));
                    return;
                }
                // R^2 mod n becomes the first operand; the client's A the second.
                self.copy_operand(MONT_R2_OUT_IDX, ARITH_OP1_IDX);
                let loaded = self.load_operand(ARITH_OP2_IDX, Transfer::First);
                self.state.set(State::MathComputeAR);
                self.start_or_abort(loaded, CR::MODE::MontgomeryMultiplication, Self::math_done);
            }

            State::MathComputeAR => {
                if !success {
                    self.math_done(Err(ErrorCode::FAIL));
                    return;
                }
                // A*R becomes the second operand; the client's B the first.
                self.copy_operand(ARITH_RESULT_IDX, ARITH_OP2_IDX);
                let loaded = self.load_operand(ARITH_OP1_IDX, Transfer::Second);
                self.state.set(State::MathComputeAB);
                self.start_or_abort(loaded, CR::MODE::MontgomeryMultiplication, Self::math_done);
            }
        }
    }
}

fn get_bitlen(data: &[u8]) -> u32 {
    data.iter().position(|&b| b != 0).map_or(0, |i| {
        (8 - data[i].leading_zeros()) + ((data.len() - 1 - i) as u32) * 8
    })
}

impl<'a> RsaCryptoBase<'a> for Pka<'a> {
    fn set_client(&'a self, client: &'a dyn Client<'a>) {
        self.rsa_client.set(client);
    }

    fn clear_data(&self) {
        self.clear_ram();
    }

    fn mod_exponent(
        &self,
        message: &'static mut [u8],
        modulus: &'static [u8],
        exponent: &'static [u8],
        result: &'static mut [u8],
    ) -> Result<
        (),
        (
            ErrorCode,
            &'static mut [u8],
            &'static [u8],
            &'static [u8],
            &'static mut [u8],
        ),
    > {
        if self.registers.sr.is_set(SR::BUSY) || self.state.get() != State::Idle {
            return Err((ErrorCode::BUSY, message, modulus, exponent, result));
        }

        if result.len() < modulus.len() || exponent.is_empty() || message.is_empty() {
            return Err((ErrorCode::SIZE, message, modulus, exponent, result));
        }

        let exp_bits = get_bitlen(exponent);
        let op_bits = get_bitlen(modulus);

        if exp_bits == 0 || op_bits == 0 {
            return Err((ErrorCode::INVAL, message, modulus, exponent, result));
        }

        self.registers.cr.modify(CR::EN::SET);
        self.wait_init_ok();

        self.state.set(State::Rsa);
        self.clear_ram();

        self.set_len(EXP_LEN_BITS_IDX, exp_bits);
        self.set_len(OPERAND_LEN_BITS_IDX, op_bits);

        self.write_slice(MODEXP_EXPONENT_IDX, exponent);
        self.write_slice(MODULUS_IDX, modulus);
        self.write_slice(MODEXP_BASE_IDX, message);

        self.message.replace(message);
        self.modulus.set(modulus);
        self.exponent.set(exponent);
        self.result.replace(result);

        self.start_operation(CR::MODE::MontgomeryModularExp);
        Ok(())
    }
}

impl EccSink for Pka<'_> {
    fn read<B: ReadByte>(&self, data: &[B]) -> usize {
        self.absorb_input(data)
    }

    fn write<D: WriteBytes>(&self, dest: D) -> usize {
        self.squeeze_output(dest)
    }
}

impl MathSink for Pka<'_> {
    fn read<B: ReadByte>(&self, data: &[B]) -> usize {
        self.absorb_input(data)
    }

    fn write<D: WriteBytes>(&self, dest: D) -> usize {
        self.squeeze_output(dest)
    }
}

impl<'a> EccCrypto<'a, P_256_P_SIZE, NistP256Constants> for Pka<'a> {
    type Sink = Self;

    fn set_client(&self, client: &'a P256Client<'a>) {
        self.ecc_client.replace(client);
    }

    fn point_addition(&self) -> Result<(), ErrorCode> {
        self.ecc_start(State::PointAddition)
    }

    fn scalar_multiplication(&self) -> Result<(), ErrorCode> {
        self.ecc_start(State::ScalarMul)
    }
}

impl<'a> VerifyEccPoint<'a, P_256_P_SIZE, NistP256Constants> for Pka<'a> {
    fn verify_point(&self) -> Result<(), ErrorCode> {
        self.ecc_start(State::VerifyPoint)
    }
}

impl<'a> ModularArithmetic<'a, SupportedOp> for Pka<'a> {
    type Sink = Self;

    fn set_client(&self, client: &'a PkaMathClient<'a>) {
        self.math_client.replace(client);
    }

    fn start_computation(
        &self,
        modulus_len: usize,
        operation: SupportedOp,
    ) -> Result<(), ErrorCode> {
        if self.math_client.is_none() {
            return Err(ErrorCode::RESERVE);
        }
        if modulus_len == 0 || modulus_len > MATH_MAX_LEN {
            return Err(ErrorCode::SIZE);
        }
        self.enable_peripheral()?;

        let state = match operation {
            SupportedOp::Addition => State::MathAddition,
            SupportedOp::Subtraction => State::MathSubtraction,
            SupportedOp::Multiplication => State::MathComputeR2,
            SupportedOp::Inverse => State::MathInvert,
            SupportedOp::Modulus => State::MathModulus,
        };
        self.math_len.set(modulus_len);
        self.state.set(state);
        self.set_len(OPERAND_LEN_BITS_IDX, (modulus_len as u32) * 8);
        // Operands are read from the deferred call, never from within this call.
        self.deferred_call.set();
        Ok(())
    }
}

impl DeferredCallClient for Pka<'_> {
    fn handle_deferred_call(&self) {
        match self.state.get() {
            State::ScalarMul => {
                let loaded = self
                    .transfer(Transfer::Scalar, &[ECC_MUL_K_IDX], P_256_P_SIZE)
                    .and_then(|()| {
                        self.load_point(Transfer::Point, ECC_MUL_IN_X_IDX, ECC_MUL_IN_Y_IDX)
                    });
                self.start_or_abort(loaded, CR::MODE::MontgomeryECC, Self::ecc_done);
            }
            State::PointAddition => {
                // Both inputs are affine; the PKA adds projective points with Z = 1.
                let mut z_coord = [0u8; P_256_P_SIZE];
                z_coord[P_256_P_SIZE - 1] = 1;
                let loaded = self
                    .load_point(Transfer::Point, ECC_ADD_PT1_X_IDX, ECC_ADD_PT1_Y_IDX)
                    .and_then(|()| {
                        self.load_point(Transfer::SecondPoint, ECC_ADD_PT2_X_IDX, ECC_ADD_PT2_Y_IDX)
                    });
                self.write_slice(ECC_ADD_PT1_Z_IDX, &z_coord);
                self.write_slice(ECC_ADD_PT2_Z_IDX, &z_coord);
                self.start_or_abort(loaded, CR::MODE::ECCCompleteAddition, Self::ecc_done);
            }
            State::VerifyPoint => {
                let loaded = self.load_point(Transfer::Point, FPCHECK_X_IDX, FPCHECK_Y_IDX);
                self.start_or_abort(loaded, CR::MODE::FpCheck, Self::ecc_done);
            }
            State::MathAddition | State::MathSubtraction => {
                // Modular addition and subtraction share one RAM layout.
                let mode = if self.state.get() == State::MathAddition {
                    CR::MODE::ModularAddition
                } else {
                    CR::MODE::ModularSubstraction
                };
                let loaded = self
                    .load_operand(MODULUS_IDX, Transfer::Modulus)
                    .and_then(|()| self.load_operand(ARITH_OP1_IDX, Transfer::First))
                    .and_then(|()| self.load_operand(ARITH_OP2_IDX, Transfer::Second));
                self.start_or_abort(loaded, mode, Self::math_done);
            }
            State::MathInvert => {
                let loaded = self
                    .load_operand(INV_RED_MODULUS_IDX, Transfer::Modulus)
                    .and_then(|()| self.load_operand(ARITH_OP1_IDX, Transfer::First));
                self.start_or_abort(loaded, CR::MODE::ModularInversion, Self::math_done);
            }
            State::MathComputeR2 => {
                // Montgomery arithmetic only works with an odd modulus.
                let loaded = self
                    .load_operand(MODULUS_IDX, Transfer::Modulus)
                    .and_then(|()| self.check_odd_modulus());
                self.start_or_abort(loaded, CR::MODE::MontgomeryOnly, Self::math_done);
            }
            State::MathModulus => {
                self.set_len(EXP_LEN_BITS_IDX, (self.math_len.get() as u32) * 8);
                let loaded = self
                    .load_operand(INV_RED_MODULUS_IDX, Transfer::Modulus)
                    .and_then(|()| self.load_operand(ARITH_OP1_IDX, Transfer::First));
                self.start_or_abort(loaded, CR::MODE::ModularReduction, Self::math_done);
            }
            _ => {}
        }
    }

    fn register(&'static self) {
        self.deferred_call.register(self);
    }
}
