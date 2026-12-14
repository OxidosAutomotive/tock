// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright OxidOS Automotive 2026.

use core::cell::Cell;
use core::ops::Range;

use kernel::ErrorCode;
use kernel::deferred_call::{DeferredCall, DeferredCallClient};
use kernel::hil::crypto::ecc::ecc_constants::{Curve, NistP256Constants, P_256_P_SIZE};
use kernel::hil::crypto::ecc::ecc_math::{EccClient, EccCrypto, EccSink, VerifyEccPoint};
use kernel::hil::crypto::modular_arithmetic::{MathClient, MathSink, ModularArithmetic};
use kernel::hil::public_key_crypto::rsa_math::{Client, RsaCryptoBase};
use kernel::processbuffer::{ReadByte, WriteByte};
use kernel::utilities::StaticRef;
use kernel::utilities::cells::{OptionalCell, TakeCell};
use tock_registers_v0::fields::FieldValue;
use tock_registers_v0::interfaces::{ReadWriteable, Readable, Writeable};
use tock_registers_v0::registers::ReadWrite;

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

const P: usize = P_256_P_SIZE;

/// A P-256 coordinate or scalar, big-endian.
type P256Bytes = [u8; P];

/// The ECC client type this driver serves.
type P256Client<'a> = dyn EccClient<P, NistP256Constants, Pka<'a>> + 'a;

/// The math client type this driver serves.
type PkaMathClient<'a> = dyn MathClient<SupportedOp, Pka<'a>> + 'a;

/// Step of an ECC or math operation.
#[derive(Copy, Clone, Debug, PartialEq)]
enum Phase {
    /// Reading the operation's `n`th client input into PKA RAM.
    Load(u8),
    /// The PKA runs the operation's `n`th hardware pass.
    Run(u8),
    /// Delivering the result to the client.
    Deliver,
}

#[derive(Copy, Clone, Debug, PartialEq)]
enum State {
    Idle,
    Rsa,
    ScalarMul(Phase),
    /// Pass 0 adds; passes 1 to 3 convert the sum from projective to affine.
    PointAddition(Phase),
    VerifyPoint(Phase),
    /// Multiplication runs three Montgomery passes: R^2 mod m, A*R, then A*B.
    Math(SupportedOp, Phase),
}

impl State {
    /// Phase of the ECC or math operation, if this is one.
    fn phase(self) -> Option<Phase> {
        match self {
            State::ScalarMul(p)
            | State::PointAddition(p)
            | State::VerifyPoint(p)
            | State::Math(_, p) => Some(p),
            State::Idle | State::Rsa => None,
        }
    }

    /// RAM slots and number length of the data moving with the client in this
    /// state, for math numbers of `math_len` bytes: one slot for a number, two (`x`, `y`) for a point.
    fn io(self, math_len: usize) -> Option<(&'static [usize], usize)> {
        let m = math_len;
        match self {
            State::ScalarMul(Phase::Load(0)) => Some((&[ECC_MUL_K_IDX], P)),
            State::ScalarMul(Phase::Load(_)) => Some((&[ECC_MUL_IN_X_IDX, ECC_MUL_IN_Y_IDX], P)),
            State::PointAddition(Phase::Load(0)) => {
                Some((&[ECC_ADD_PT1_X_IDX, ECC_ADD_PT1_Y_IDX], P))
            }
            State::PointAddition(Phase::Load(_)) => {
                Some((&[ECC_ADD_PT2_X_IDX, ECC_ADD_PT2_Y_IDX], P))
            }
            State::VerifyPoint(Phase::Load(_)) => Some((&[FPCHECK_X_IDX, FPCHECK_Y_IDX], P)),
            State::ScalarMul(Phase::Deliver) | State::PointAddition(Phase::Deliver) => {
                Some((&[ECC_OUT_X_IDX, ECC_OUT_Y_IDX], P))
            }

            State::Math(
                SupportedOp::Addition | SupportedOp::Subtraction | SupportedOp::Multiplication,
                Phase::Load(0),
            ) => Some((&[MODULUS_IDX], m)),
            State::Math(SupportedOp::Inverse | SupportedOp::Modulus, Phase::Load(0)) => {
                Some((&[INV_RED_MODULUS_IDX], m))
            }
            // Multiplication puts A next to R^2, then B next to A*R.
            State::Math(SupportedOp::Multiplication, Phase::Load(1)) => Some((&[ARITH_OP2_IDX], m)),
            State::Math(SupportedOp::Multiplication, Phase::Load(_)) => Some((&[ARITH_OP1_IDX], m)),
            State::Math(_, Phase::Load(1)) => Some((&[ARITH_OP1_IDX], m)),
            State::Math(_, Phase::Load(_)) => Some((&[ARITH_OP2_IDX], m)),
            State::Math(_, Phase::Deliver) => Some((&[ARITH_RESULT_IDX], m)),

            _ => None,
        }
    }

    /// The state after the current step has finished successfully.
    fn next(self) -> State {
        match self {
            State::ScalarMul(Phase::Load(0)) => State::ScalarMul(Phase::Load(1)),
            State::ScalarMul(Phase::Load(_)) => State::ScalarMul(Phase::Run(0)),
            State::ScalarMul(Phase::Run(_)) => State::ScalarMul(Phase::Deliver),

            State::PointAddition(Phase::Load(0)) => State::PointAddition(Phase::Load(1)),
            State::PointAddition(Phase::Load(_)) => State::PointAddition(Phase::Run(0)),
            State::PointAddition(Phase::Run(n)) if n < 3 => State::PointAddition(Phase::Run(n + 1)),
            State::PointAddition(Phase::Run(_)) => State::PointAddition(Phase::Deliver),

            State::VerifyPoint(Phase::Load(_)) => State::VerifyPoint(Phase::Run(0)),
            State::VerifyPoint(Phase::Run(_)) => State::VerifyPoint(Phase::Deliver),

            // Multiplication loads one input before each pass.
            State::Math(SupportedOp::Multiplication, Phase::Load(n)) => {
                State::Math(SupportedOp::Multiplication, Phase::Run(n))
            }
            State::Math(SupportedOp::Multiplication, Phase::Run(n)) if n < 2 => {
                State::Math(SupportedOp::Multiplication, Phase::Load(n + 1))
            }
            // Addition and subtraction take a modulus and two operands, the
            // others a modulus and one.
            State::Math(
                op @ (SupportedOp::Addition | SupportedOp::Subtraction),
                Phase::Load(n),
            ) if n < 2 => State::Math(op, Phase::Load(n + 1)),
            State::Math(op @ (SupportedOp::Inverse | SupportedOp::Modulus), Phase::Load(0)) => {
                State::Math(op, Phase::Load(1))
            }
            State::Math(op, Phase::Load(_)) => State::Math(op, Phase::Run(0)),
            State::Math(op, Phase::Run(_)) => State::Math(op, Phase::Deliver),

            _ => State::Idle,
        }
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
    /// Bytes of the current client input or output moved so far.
    pos: Cell<usize>,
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
            pos: Cell::new(0),
            ecc_x: Cell::new([0; P]),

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
        // the operands written by `write_slice` and the sink, which write no
        // terminators.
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

    fn load_p256_parameters(&self) {
        let bits = (P as u32) << 3;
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

    /// Copies a projective-to-affine result back in as the next pass's input.
    fn feed_affine_to_projective(&self) -> P256Bytes {
        let mut x = [0u8; P];
        let mut y = [0u8; P];
        self.read_slice(ECC_OUT_X_IDX, &mut x);
        self.read_slice(ECC_OUT_Y_IDX, &mut y);
        self.write_slice(ECC_ADD_OUT_X_IDX, &x);
        self.write_slice(ECC_ADD_OUT_Y_IDX, &y);
        x
    }

    /// Zeroes the RAM slot for a `len`-byte number at `idx`, including the two
    /// zero words the PKA expects after every operand.
    fn clear_operand(&self, idx: usize, len: usize) {
        for cell in &self.registers.ram[idx..idx + len.div_ceil(4) + 2] {
            cell.set(0);
        }
    }

    /// Copies a Montgomery result of a `math_len`-byte modulus between RAM
    /// slots and terminates it.
    ///
    /// One word more than `math_len` covers is copied: the PKA does not
    /// always reduce these results fully, so they can be up to one bit longer
    /// than the modulus.
    fn copy_operand(&self, from: usize, to: usize) {
        let words = self.math_len.get().div_ceil(4) + 1;
        for i in 0..words {
            let word = self.registers.ram[from + i].get();
            self.registers.ram[to + i].set(word);
        }
        self.registers.ram[to + words].set(0);
        self.registers.ram[to + words + 1].set(0);
    }

    // ---- Client data ----------------------------------------------------------
    //
    // PKA RAM holds numbers least significant word first, each word a native
    // `u32`, while clients see them big-endian. The byte at stream position
    // `at` of a `len`-byte number has significance `s = len - 1 - at % len`,
    // so it lives in word `slot + s / 4`, at big-endian byte `3 - s % 4` of
    // that word.

    /// Calls the client data callback for the current state, with this
    /// driver as the sink.
    fn request(&self) -> Result<usize, ErrorCode> {
        match self.state.get() {
            State::ScalarMul(Phase::Load(0)) => self.ecc_client.map(|c| c.read_scalar(self)),
            State::ScalarMul(Phase::Load(_))
            | State::PointAddition(Phase::Load(0))
            | State::VerifyPoint(Phase::Load(_)) => self.ecc_client.map(|c| c.read_point(self)),
            State::PointAddition(Phase::Load(_)) => {
                self.ecc_client.map(|c| c.read_second_point(self))
            }
            State::ScalarMul(Phase::Deliver) | State::PointAddition(Phase::Deliver) => {
                self.ecc_client.map(|c| c.write_point(self))
            }

            State::Math(_, Phase::Load(0)) => self.math_client.map(|c| c.read_modulus(self)),
            State::Math(_, Phase::Load(1)) => self.math_client.map(|c| c.read_number(self)),
            State::Math(_, Phase::Load(_)) => self.math_client.map(|c| c.read_second_number(self)),
            State::Math(_, Phase::Deliver) => self.math_client.map(|c| c.write_number(self)),

            _ => None,
        }
        .unwrap_or(Err(ErrorCode::FAIL))
    }

    /// Moves the current state's input or output between the client and PKA
    /// RAM. A callback whose count is zero, or differs from what the sink
    /// moved, aborts with `SIZE`.
    fn transfer(&self) -> Result<(), ErrorCode> {
        let Some((slots, len)) = self.state.get().io(self.math_len.get()) else {
            return Ok(());
        };
        let total = slots.len() * len;
        self.pos.set(0);
        while self.pos.get() < total {
            let before = self.pos.get();
            let n = self.request()?;
            if n == 0 || n != self.pos.get() - before {
                return Err(ErrorCode::SIZE);
            }
        }
        Ok(())
    }

    /// RAM word holding byte `at` of the `len`-byte numbers in `slots`, and
    /// the range of that word's big-endian bytes from that byte to the end of
    /// the word. The stream walks a word from its most significant byte
    /// down, and a number ends on a word's least significant byte.
    fn word_at(&self, slots: &[usize], len: usize, at: usize) -> (&ReadWrite<u32>, Range<usize>) {
        let sig = len - 1 - at % len;
        (
            &self.registers.ram[slots[at / len] + sig / 4],
            3 - sig % 4..4,
        )
    }

    /// Sink `read`: copies a prefix of `data` into the input being loaded.
    fn sink_read<B: ReadByte>(&self, data: &[B]) -> usize {
        let (Some(Phase::Load(_)), Some((slots, len))) = (
            self.state.get().phase(),
            self.state.get().io(self.math_len.get()),
        ) else {
            return 0;
        };
        let pos = self.pos.get();
        let n = data.len().min(slots.len() * len - pos);
        let mut done = 0;
        while done < n {
            let (word, bytes) = self.word_at(slots, len, pos + done);
            let run = bytes.len().min(n - done);
            let mut be = word.get().to_be_bytes();
            B::copy_into(
                &data[done..done + run],
                &mut be[bytes.start..bytes.start + run],
            );
            word.set(u32::from_be_bytes(be));
            done += run;
        }
        self.pos.set(pos + n);
        n
    }

    /// Sink `write`: fills a prefix of `dest` from the result being delivered.
    fn sink_write<D: WriteByte>(&self, dest: &[D]) -> usize {
        let (Some(Phase::Deliver), Some((slots, len))) = (
            self.state.get().phase(),
            self.state.get().io(self.math_len.get()),
        ) else {
            return 0;
        };
        let pos = self.pos.get();
        let n = dest.len().min(slots.len() * len - pos);
        let mut done = 0;
        while done < n {
            let (word, bytes) = self.word_at(slots, len, pos + done);
            let run = bytes.len().min(n - done);
            let be = word.get().to_be_bytes();
            D::copy_from(&dest[done..done + run], &be[bytes.start..bytes.start + run]);
            done += run;
        }
        self.pos.set(pos + n);
        n
    }

    // ---- Operation flow -------------------------------------------------------

    /// Drives the current operation forward from its current state: loads
    /// inputs until the next hardware pass starts, or delivers the result and
    /// finishes.
    fn step(&self) {
        loop {
            let state = self.state.get();
            let Some(phase) = state.phase() else {
                return;
            };
            match phase {
                Phase::Load(_) => {
                    // The sink only replaces the bytes the client sends, so
                    // clear the slots first: an earlier pass may have left a
                    // value there, and a Montgomery result is not always
                    // fully reduced, so its bits can reach past the new
                    // number's last byte.
                    if let Some((slots, len)) = state.io(self.math_len.get()) {
                        for &slot in slots {
                            self.clear_operand(slot, len);
                        }
                    }
                    if let Err(e) = self.transfer() {
                        return self.finish(Err(e));
                    }
                    if let State::Math(_, Phase::Load(0)) = state {
                        if let Err(e) = self.set_modulus_bits() {
                            return self.finish(Err(e));
                        }
                    }
                    self.state.set(state.next());
                }
                Phase::Run(_) => {
                    match self.prepare_pass() {
                        Ok(mode) => self.start_operation(mode),
                        Err(e) => self.finish(Err(e)),
                    }
                    return;
                }
                Phase::Deliver => {
                    let result = if let State::VerifyPoint(_) = state {
                        if self.registers.ram[FPCHECK_RESULT_IDX].get() == ECC_RESULT_OK {
                            Ok(())
                        } else {
                            Err(ErrorCode::INVAL)
                        }
                    } else {
                        self.transfer()
                    };
                    return self.finish(result);
                }
            }
        }
    }

    /// Gives the PKA the bit length of the math modulus just loaded, as its
    /// operand length.
    ///
    /// The length is m's real bit length, not `math_len * 8`: the Montgomery
    /// parameter computation does not finish when the modulus has leading zero
    /// bits. A zero modulus has no usable length and is rejected with `INVAL`.
    fn set_modulus_bits(&self) -> Result<(), ErrorCode> {
        let Some((slots, len)) = self.state.get().io(self.math_len.get()) else {
            return Err(ErrorCode::FAIL);
        };
        let mut bits = 0;
        for (i, word) in self.registers.ram[slots[0]..slots[0] + len.div_ceil(4)]
            .iter()
            .enumerate()
        {
            let value = word.get();
            if value != 0 {
                bits = 32 * i as u32 + 32 - value.leading_zeros();
            }
        }
        if bits == 0 {
            return Err(ErrorCode::INVAL);
        }
        self.set_len(OPERAND_LEN_BITS_IDX, bits);
        Ok(())
    }

    /// Readies PKA RAM for the current hardware pass and returns its mode.
    fn prepare_pass(&self) -> Result<FieldValue<u32, CR::Register>, ErrorCode> {
        Ok(match self.state.get() {
            State::ScalarMul(_) => CR::MODE::MontgomeryECC,
            State::VerifyPoint(_) => CR::MODE::FpCheck,
            State::PointAddition(Phase::Run(0)) => {
                // Both inputs are affine; the PKA adds projective points with Z = 1.
                let mut z_coord = [0u8; P];
                z_coord[P - 1] = 1;
                self.write_slice(ECC_ADD_PT1_Z_IDX, &z_coord);
                self.write_slice(ECC_ADD_PT2_Z_IDX, &z_coord);
                CR::MODE::ECCCompleteAddition
            }
            State::PointAddition(Phase::Run(1)) => CR::MODE::ECCProjectiveToAffine,
            State::PointAddition(Phase::Run(2)) => {
                self.feed_affine_to_projective();
                CR::MODE::ECCProjectiveToAffine
            }
            State::PointAddition(_) => {
                // Pass 3 yields y; keep the x from pass 2 for delivery.
                self.ecc_x.set(self.feed_affine_to_projective());
                CR::MODE::ECCProjectiveToAffine
            }

            State::Math(SupportedOp::Addition, _) => CR::MODE::ModularAddition,
            State::Math(SupportedOp::Subtraction, _) => CR::MODE::ModularSubstraction,
            State::Math(SupportedOp::Inverse, _) => {
                // 0 has no inverse, and the PKA never finishes inverting it.
                let words = self.math_len.get().div_ceil(4);
                let operand = &self.registers.ram[ARITH_OP1_IDX..ARITH_OP1_IDX + words];
                if operand.iter().all(|word| word.get() == 0) {
                    return Err(ErrorCode::INVAL);
                }
                CR::MODE::ModularInversion
            }
            State::Math(SupportedOp::Modulus, _) => {
                self.set_len(EXP_LEN_BITS_IDX, (self.math_len.get() as u32) * 8);
                CR::MODE::ModularReduction
            }
            State::Math(SupportedOp::Multiplication, Phase::Run(0)) => {
                // Montgomery arithmetic only works with an odd modulus. The
                // least significant byte is in the lowest bits of the first word.
                if self.registers.ram[MODULUS_IDX].get() & 1 == 0 {
                    return Err(ErrorCode::INVAL);
                }
                CR::MODE::MontgomeryOnly
            }
            State::Math(SupportedOp::Multiplication, Phase::Run(1)) => {
                // R^2 mod m becomes the first operand, next to A.
                self.copy_operand(MONT_R2_OUT_IDX, ARITH_OP1_IDX);
                CR::MODE::MontgomeryMultiplication
            }
            State::Math(SupportedOp::Multiplication, _) => {
                // A*R becomes the second operand, next to B.
                self.copy_operand(ARITH_RESULT_IDX, ARITH_OP2_IDX);
                CR::MODE::MontgomeryMultiplication
            }

            State::Idle | State::Rsa => return Err(ErrorCode::FAIL),
        })
    }

    /// Ends the current ECC or math operation with exactly one completion
    /// callback.
    ///
    /// PKA RAM is wiped first: it may hold secrets. The state is freed before
    /// the callback, so a new operation can start from there.
    fn finish(&self, result: Result<(), ErrorCode>) {
        let state = self.state.get();
        self.clear_ram();
        self.state.set(State::Idle);
        if let State::Math(..) = state {
            self.math_client
                .map(|client| client.computation_completed(result));
        } else {
            self.ecc_client.map(|client| client.operation_done(result));
        }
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

            _ if !success => self.finish(Err(ErrorCode::FAIL)),

            state => {
                let next = state.next();
                if next == State::PointAddition(Phase::Deliver) {
                    // Pass 3 yielded y; put back the x kept from pass 2 so the
                    // point is delivered from `ECC_OUT_X || ECC_OUT_Y`.
                    self.write_slice(ECC_OUT_X_IDX, &self.ecc_x.get());
                }
                self.state.set(next);
                self.step();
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
        self.sink_read(data)
    }

    fn write<D: WriteByte>(&self, dest: &[D]) -> usize {
        self.sink_write(dest)
    }
}

impl MathSink for Pka<'_> {
    fn read<B: ReadByte>(&self, data: &[B]) -> usize {
        self.sink_read(data)
    }

    fn write<D: WriteByte>(&self, dest: &[D]) -> usize {
        self.sink_write(dest)
    }
}

impl<'a> EccCrypto<'a, P, NistP256Constants> for Pka<'a> {
    type Sink = Self;

    fn set_client(&self, client: &'a P256Client<'a>) {
        self.ecc_client.replace(client);
    }

    fn point_addition(&self) -> Result<(), ErrorCode> {
        self.ecc_start(State::PointAddition(Phase::Load(0)))
    }

    fn scalar_multiplication(&self) -> Result<(), ErrorCode> {
        self.ecc_start(State::ScalarMul(Phase::Load(0)))
    }
}

impl<'a> VerifyEccPoint<'a, P, NistP256Constants> for Pka<'a> {
    fn verify_point(&self) -> Result<(), ErrorCode> {
        self.ecc_start(State::VerifyPoint(Phase::Load(0)))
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
        self.math_len.set(modulus_len);
        self.state.set(State::Math(operation, Phase::Load(0)));
        // Operands are read from the deferred call, never from within this call.
        self.deferred_call.set();
        Ok(())
    }
}

impl DeferredCallClient for Pka<'_> {
    fn handle_deferred_call(&self) {
        self.step();
    }

    fn register(&'static self) {
        self.deferred_call.register(self);
    }
}
