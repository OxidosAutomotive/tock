// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright OxidOS Automotive 2026.
// Copyright Tock Contributors 2026.

#![no_std]
#![no_main]

use kernel::capabilities::{self, MemoryAllocationCapability};
use kernel::component::Component;
use kernel::debug;
use kernel::debug::PanicResources;
use kernel::hil::gpio::{Configure, Output};
use kernel::hil::symmetric_encryption::AES256;
use kernel::platform::chip::Chip;
use kernel::platform::{KernelResources, SyscallDriverLookup};
use kernel::utilities::StaticRef;
use kernel::utilities::single_thread_value::SingleThreadValue;
use kernel::{create_capability, static_init};

use stm32u545::gpio::PinId;
use stm32u545::usart::{USART1_BASE, UsartRegisters};

use core::cell::Cell;
use kernel::ErrorCode;
use kernel::hil::crypto::ecc::ecc_constants::{Curve, NistP256Constants, P_256_P_SIZE};
use kernel::hil::crypto::ecc::ecc_math::{EccClient, EccCrypto, EccSink, VerifyEccPoint};
use kernel::hil::crypto::modular_arithmetic::{MathClient, MathSink, ModularArithmetic};
use stm32u545::pkc::constants::SupportedOp;
use stm32u545::pkc::pka::Pka;

pub mod io;

// ---- PKA tests (quick and dirty) -------------------------------------------

const fn hex<const N: usize>(s: &str) -> [u8; N] {
    const fn nib(c: u8) -> u8 {
        match c {
            b'0'..=b'9' => c - b'0',
            b'a'..=b'f' => c - b'a' + 10,
            b'A'..=b'F' => c - b'A' + 10,
            _ => panic!("bad hex digit"),
        }
    }
    let s = s.as_bytes();
    assert!(s.len() == 2 * N);
    let mut out = [0; N];
    let mut i = 0;
    while i < N {
        out[i] = (nib(s[2 * i]) << 4) | nib(s[2 * i + 1]);
        i += 1;
    }
    out
}

const fn cat<const N: usize>(x: &[u8], y: &[u8]) -> [u8; N] {
    let mut out = [0; N];
    let mut i = 0;
    while i < x.len() {
        out[i] = x[i];
        i += 1;
    }
    let mut j = 0;
    while j < y.len() {
        out[i + j] = y[j];
        j += 1;
    }
    out
}

const fn scalar(k: u8) -> [u8; P_256_P_SIZE] {
    let mut out = [0; P_256_P_SIZE];
    out[P_256_P_SIZE - 1] = k;
    out
}

const G: [u8; 64] = cat(
    &NistP256Constants::GENERATOR.0,
    &NistP256Constants::GENERATOR.1,
);
const G_BAD: [u8; 64] = {
    let mut p = G;
    p[63] ^= 1;
    p
};
const G2: [u8; 64] = hex(concat!(
    "7CF27B188D034F7E8A52380304B51AC3C08969E277F21B35A60B48FC47669978",
    "07775510DB8ED040293D9AC69F7430DBBA7DADE63CE982299E04B79D227873D1"
));
const G3: [u8; 64] = hex(concat!(
    "5ECBE4D1A6330A44C8F7EF951D4BF165E6C6B721EFADA985FB41661BC6E7FD6C",
    "8734640C4998FF7E374B06CE1A64A2ECD82AB036384FB83D9A79B127A27D5032"
));
const K2: [u8; P_256_P_SIZE] = scalar(2);
const K3: [u8; P_256_P_SIZE] = scalar(3);

/// `a - b` for big-endian numbers with `a >= b`.
const fn sub<const N: usize>(a: &[u8; N], b: &[u8; N]) -> [u8; N] {
    let mut out = [0; N];
    let mut borrow = 0i16;
    let mut i = N;
    while i > 0 {
        i -= 1;
        let d = a[i] as i16 - b[i] as i16 - borrow;
        borrow = if d < 0 { 1 } else { 0 };
        out[i] = (d + 256 * borrow) as u8;
    }
    out
}

/// The `x` (`second == false`) or `y` coordinate of a point `x || y`.
const fn coord(p: &[u8; 64], second: bool) -> [u8; P_256_P_SIZE] {
    let mut out = [0; P_256_P_SIZE];
    let off = if second { P_256_P_SIZE } else { 0 };
    let mut i = 0;
    while i < P_256_P_SIZE {
        out[i] = p[off + i];
        i += 1;
    }
    out
}

/// `-P = (x, p - y)`.
const fn neg(p: &[u8; 64]) -> [u8; 64] {
    cat(
        &coord(p, false),
        &sub(&NistP256Constants::P, &coord(p, true)),
    )
}

const K1: [u8; P_256_P_SIZE] = scalar(1);
const N_MINUS_1: [u8; P_256_P_SIZE] = sub(&NistP256Constants::N, &scalar(1));
const N_MINUS_2: [u8; P_256_P_SIZE] = sub(&NistP256Constants::N, &scalar(2));
const NEG_G: [u8; 64] = neg(&G);
const NEG_G2: [u8; 64] = neg(&G2);
const ZERO_POINT: [u8; 64] = [0; 64];

#[derive(Clone, Copy)]
enum TestOp {
    EccAdd,
    EccMul,
    EccVerify,
    Math(SupportedOp, usize),
}

struct PkaCase {
    name: &'static str,
    op: TestOp,
    /// Scalar (ECC) or modulus (math).
    a: &'static [u8],
    /// First point (ECC) or first number (math).
    b: &'static [u8],
    /// Second point (ECC) or second number (math).
    c: &'static [u8],
    /// Bytes offered per data callback; 0 makes the client report zero.
    chunk: usize,
    expect: Result<&'static [u8], ErrorCode>,
}

const M241: &[u8] = &[0, 0, 0, 241];

/// `v` as an `N`-byte big-endian number.
const fn be<const N: usize>(v: u64) -> [u8; N] {
    let mut out = [0; N];
    let mut i = 0;
    while i < N && i < 8 {
        out[N - 1 - i] = (v >> (8 * i)) as u8;
        i += 1;
    }
    out
}

// 241 padded to 8 bytes: a whole leading zero word above the modulus.
const M241_8: [u8; 8] = be(241);
const V3_8: [u8; 8] = be(3);
const V100_8: [u8; 8] = be(100);
const V200_8: [u8; 8] = be(200);
const V2POW32_8: [u8; 8] = be(1 << 32);
const R15_8: [u8; 8] = be(15);
const R59_8: [u8; 8] = be(59);
const R161_8: [u8; 8] = be(161);
const R238_8: [u8; 8] = be(238);

// The P-256 field prime: a modulus that fills all 32 bytes.
const V100_32: [u8; 32] = be(100);
const V200_32: [u8; 32] = be(200);
const R20000_32: [u8; 32] = be(20000);
const P_MINUS_1: [u8; 32] = sub(&NistP256Constants::P, &be(1));
const P_MINUS_2: [u8; 32] = sub(&NistP256Constants::P, &be(2));
const R1_32: [u8; 32] = be(1);
const V5_8: [u8; 8] = be(5);
const V7_8: [u8; 8] = be(7);
const R239_8: [u8; 8] = be(239);

// `chunk` values that make the client misbehave instead of moving data
// normally. Data it does move goes in chunks of 64 bytes.
/// Input callbacks return `Err(CANCEL)`.
const FAIL_INPUT: usize = 1000;
/// Output callbacks return `Err(CANCEL)`.
const FAIL_OUTPUT: usize = 1001;
/// Input callbacks report one byte more than the sink moved.
const OVERCOUNT_INPUT: usize = 1002;
/// Output callbacks report zero bytes.
const ZERO_OUTPUT: usize = 1003;

static PKA_CASES: [PkaCase; 63] = [
    PkaCase {
        name: "ecc verify G",
        op: TestOp::EccVerify,
        a: &[],
        b: &G,
        c: &[],
        chunk: 64,
        expect: Ok(&[]),
    },
    PkaCase {
        name: "ecc verify bad point",
        op: TestOp::EccVerify,
        a: &[],
        b: &G_BAD,
        c: &[],
        chunk: 64,
        expect: Err(ErrorCode::INVAL),
    },
    PkaCase {
        name: "ecc 2*G",
        op: TestOp::EccMul,
        a: &K2,
        b: &G,
        c: &[],
        chunk: 64,
        expect: Ok(&G2),
    },
    PkaCase {
        name: "ecc 3*G chunk 3",
        op: TestOp::EccMul,
        a: &K3,
        b: &G,
        c: &[],
        chunk: 3,
        expect: Ok(&G3),
    },
    PkaCase {
        name: "ecc G+2G chunk 7",
        op: TestOp::EccAdd,
        a: &[],
        b: &G,
        c: &G2,
        chunk: 7,
        expect: Ok(&G3),
    },
    PkaCase {
        name: "ecc G+G",
        op: TestOp::EccAdd,
        a: &[],
        b: &G,
        c: &G,
        chunk: 64,
        expect: Ok(&G2),
    },
    PkaCase {
        name: "ecc zero count",
        op: TestOp::EccMul,
        a: &K2,
        b: &G,
        c: &[],
        chunk: 0,
        expect: Err(ErrorCode::SIZE),
    },
    PkaCase {
        name: "math 200+100 mod 241",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: M241,
        b: &[0, 0, 0, 200],
        c: &[0, 0, 0, 100],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 59]),
    },
    PkaCase {
        name: "math 5-7 mod 241",
        op: TestOp::Math(SupportedOp::Subtraction, 4),
        a: M241,
        b: &[0, 0, 0, 5],
        c: &[0, 0, 0, 7],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 239]),
    },
    PkaCase {
        name: "math 200*100 mod 0xfffffffb chunk 1",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: &[0xff, 0xff, 0xff, 0xfb],
        b: &[0, 0, 0, 200],
        c: &[0, 0, 0, 100],
        chunk: 1,
        expect: Ok(&[0, 0, 0x4e, 0x20]),
    },
    PkaCase {
        name: "math 3^-1 mod 241",
        op: TestOp::Math(SupportedOp::Inverse, 4),
        a: M241,
        b: &[0, 0, 0, 3],
        c: &[],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 161]),
    },
    PkaCase {
        name: "math 1000 mod 241",
        op: TestOp::Math(SupportedOp::Modulus, 4),
        a: M241,
        b: &[0, 0, 0x03, 0xe8],
        c: &[],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 36]),
    },
    PkaCase {
        name: "math mul even modulus",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: &[0, 0, 0, 240],
        b: &[0, 0, 0, 2],
        c: &[0, 0, 0, 3],
        chunk: 64,
        expect: Err(ErrorCode::INVAL),
    },
    PkaCase {
        name: "math 5-byte add chunk 2",
        op: TestOp::Math(SupportedOp::Addition, 5),
        a: &[1, 0, 0, 0, 7],
        b: &[0, 0xff, 0xff, 0xff, 0xff],
        c: &[0, 0, 0, 0, 0x10],
        chunk: 2,
        expect: Ok(&[0, 0, 0, 0, 8]),
    },
    PkaCase {
        name: "math zero count",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: M241,
        b: &[0, 0, 0, 1],
        c: &[0, 0, 0, 1],
        chunk: 0,
        expect: Err(ErrorCode::SIZE),
    },
    // ---- Modulus length cases ----
    PkaCase {
        name: "math 1-byte 200*100 mod 241",
        op: TestOp::Math(SupportedOp::Multiplication, 1),
        a: &[241],
        b: &[200],
        c: &[100],
        chunk: 64,
        expect: Ok(&[238]),
    },
    PkaCase {
        name: "math 2*2 mod 3 (2-bit modulus)",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: &[0, 0, 0, 3],
        b: &[0, 0, 0, 2],
        c: &[0, 0, 0, 2],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 1]),
    },
    PkaCase {
        name: "math 5-byte (2^32-1)*2 mod 2^32+7",
        op: TestOp::Math(SupportedOp::Multiplication, 5),
        a: &[1, 0, 0, 0, 7],
        b: &[0, 0xff, 0xff, 0xff, 0xff],
        c: &[0, 0, 0, 0, 2],
        chunk: 3,
        expect: Ok(&[0, 0xff, 0xff, 0xff, 0xf7]),
    },
    PkaCase {
        name: "math 8-byte 200*100 mod 241",
        op: TestOp::Math(SupportedOp::Multiplication, 8),
        a: &M241_8,
        b: &V200_8,
        c: &V100_8,
        chunk: 64,
        expect: Ok(&R238_8),
    },
    PkaCase {
        name: "math 8-byte 200+100 mod 241",
        op: TestOp::Math(SupportedOp::Addition, 8),
        a: &M241_8,
        b: &V200_8,
        c: &V100_8,
        chunk: 64,
        expect: Ok(&R59_8),
    },
    PkaCase {
        name: "math 8-byte 3^-1 mod 241",
        op: TestOp::Math(SupportedOp::Inverse, 8),
        a: &M241_8,
        b: &V3_8,
        c: &[],
        chunk: 64,
        expect: Ok(&R161_8),
    },
    PkaCase {
        name: "math 8-byte 2^32 mod 241",
        op: TestOp::Math(SupportedOp::Modulus, 8),
        a: &M241_8,
        b: &V2POW32_8,
        c: &[],
        chunk: 64,
        expect: Ok(&R15_8),
    },
    PkaCase {
        name: "math 32-byte 200*100 mod p256",
        op: TestOp::Math(SupportedOp::Multiplication, 32),
        a: &NistP256Constants::P,
        b: &V200_32,
        c: &V100_32,
        chunk: 64,
        expect: Ok(&R20000_32),
    },
    PkaCase {
        name: "math zero modulus",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: &[0, 0, 0, 0],
        b: &[0, 0, 0, 1],
        c: &[0, 0, 0, 1],
        chunk: 64,
        expect: Err(ErrorCode::INVAL),
    },
    PkaCase {
        name: "math 200*100 mod 241 chunk 1",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: M241,
        b: &[0, 0, 0, 200],
        c: &[0, 0, 0, 100],
        chunk: 1,
        expect: Ok(&[0, 0, 0, 238]),
    }, // ---- ECC identities ----
    PkaCase {
        name: "ecc 1*G = G",
        op: TestOp::EccMul,
        a: &K1,
        b: &G,
        c: &[],
        chunk: 64,
        expect: Ok(&G),
    },
    PkaCase {
        name: "ecc (n-1)*G = -G",
        op: TestOp::EccMul,
        a: &N_MINUS_1,
        b: &G,
        c: &[],
        chunk: 64,
        expect: Ok(&NEG_G),
    },
    PkaCase {
        name: "ecc (n-2)*G = -2G",
        op: TestOp::EccMul,
        a: &N_MINUS_2,
        b: &G,
        c: &[],
        chunk: 64,
        expect: Ok(&NEG_G2),
    },
    PkaCase {
        name: "ecc 2*G chunk 1",
        op: TestOp::EccMul,
        a: &K2,
        b: &G,
        c: &[],
        chunk: 1,
        expect: Ok(&G2),
    },
    PkaCase {
        name: "ecc 3G + -G = 2G",
        op: TestOp::EccAdd,
        a: &[],
        b: &G3,
        c: &NEG_G,
        chunk: 64,
        expect: Ok(&G2),
    },
    PkaCase {
        name: "ecc 2G + -G = G",
        op: TestOp::EccAdd,
        a: &[],
        b: &G2,
        c: &NEG_G,
        chunk: 64,
        expect: Ok(&G),
    },
    PkaCase {
        name: "ecc 2G + G = 3G",
        op: TestOp::EccAdd,
        a: &[],
        b: &G2,
        c: &G,
        chunk: 64,
        expect: Ok(&G3),
    },
    PkaCase {
        name: "ecc verify -G",
        op: TestOp::EccVerify,
        a: &[],
        b: &NEG_G,
        c: &[],
        chunk: 64,
        expect: Ok(&[]),
    },
    PkaCase {
        name: "ecc verify 3G chunk 1",
        op: TestOp::EccVerify,
        a: &[],
        b: &G3,
        c: &[],
        chunk: 1,
        expect: Ok(&[]),
    },
    PkaCase {
        name: "ecc verify (0, 0)",
        op: TestOp::EccVerify,
        a: &[],
        b: &ZERO_POINT,
        c: &[],
        chunk: 64,
        expect: Err(ErrorCode::INVAL),
    },
    // ---- ECC client misbehaviour ----
    PkaCase {
        name: "ecc input error",
        op: TestOp::EccMul,
        a: &K2,
        b: &G,
        c: &[],
        chunk: FAIL_INPUT,
        expect: Err(ErrorCode::CANCEL),
    },
    PkaCase {
        name: "ecc output error",
        op: TestOp::EccMul,
        a: &K2,
        b: &G,
        c: &[],
        chunk: FAIL_OUTPUT,
        expect: Err(ErrorCode::CANCEL),
    },
    PkaCase {
        name: "ecc input overcount",
        op: TestOp::EccVerify,
        a: &[],
        b: &G,
        c: &[],
        chunk: OVERCOUNT_INPUT,
        expect: Err(ErrorCode::SIZE),
    },
    PkaCase {
        name: "ecc output zero count",
        op: TestOp::EccMul,
        a: &K2,
        b: &G,
        c: &[],
        chunk: ZERO_OUTPUT,
        expect: Err(ErrorCode::SIZE),
    },
    // ---- Math edge values ----
    PkaCase {
        name: "math 200+41 = m -> 0",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: M241,
        b: &[0, 0, 0, 200],
        c: &[0, 0, 0, 41],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 0]),
    },
    PkaCase {
        name: "math 240+0 -> 240",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: M241,
        b: &[0, 0, 0, 240],
        c: &[0, 0, 0, 0],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 240]),
    },
    PkaCase {
        name: "math 5-5 -> 0",
        op: TestOp::Math(SupportedOp::Subtraction, 4),
        a: M241,
        b: &[0, 0, 0, 5],
        c: &[0, 0, 0, 5],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 0]),
    },
    PkaCase {
        name: "math 8-byte 5-7 mod 241",
        op: TestOp::Math(SupportedOp::Subtraction, 8),
        a: &M241_8,
        b: &V5_8,
        c: &V7_8,
        chunk: 64,
        expect: Ok(&R239_8),
    },
    PkaCase {
        name: "math 0*200 -> 0",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: M241,
        b: &[0, 0, 0, 0],
        c: &[0, 0, 0, 200],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 0]),
    },
    PkaCase {
        name: "math 1*200 -> 200",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: M241,
        b: &[0, 0, 0, 1],
        c: &[0, 0, 0, 200],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 200]),
    },
    PkaCase {
        name: "math 240*240 -> 1",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: M241,
        b: &[0, 0, 0, 240],
        c: &[0, 0, 0, 240],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 1]),
    },
    PkaCase {
        name: "math 32-byte (p-1)^2 mod p -> 1",
        op: TestOp::Math(SupportedOp::Multiplication, 32),
        a: &NistP256Constants::P,
        b: &P_MINUS_1,
        c: &P_MINUS_1,
        chunk: 64,
        expect: Ok(&R1_32),
    },
    PkaCase {
        name: "math 32-byte (p-1)+(p-1) mod p",
        op: TestOp::Math(SupportedOp::Addition, 32),
        a: &NistP256Constants::P,
        b: &P_MINUS_1,
        c: &P_MINUS_1,
        chunk: 64,
        expect: Ok(&P_MINUS_2),
    },
    PkaCase {
        name: "math 1^-1 -> 1",
        op: TestOp::Math(SupportedOp::Inverse, 4),
        a: M241,
        b: &[0, 0, 0, 1],
        c: &[],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 1]),
    },
    PkaCase {
        name: "math 240^-1 -> 240",
        op: TestOp::Math(SupportedOp::Inverse, 4),
        a: M241,
        b: &[0, 0, 0, 240],
        c: &[],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 240]),
    },
    PkaCase {
        name: "math 200 mod 241 -> 200",
        op: TestOp::Math(SupportedOp::Modulus, 4),
        a: M241,
        b: &[0, 0, 0, 200],
        c: &[],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 200]),
    },
    PkaCase {
        name: "math 241 mod 241 -> 0",
        op: TestOp::Math(SupportedOp::Modulus, 4),
        a: M241,
        b: &[0, 0, 0, 241],
        c: &[],
        chunk: 64,
        expect: Ok(&[0, 0, 0, 0]),
    },
    PkaCase {
        name: "math 0xffffffff mod 241 chunk 3",
        op: TestOp::Math(SupportedOp::Modulus, 4),
        a: M241,
        b: &[0xff, 0xff, 0xff, 0xff],
        c: &[],
        chunk: 3,
        expect: Ok(&[0, 0, 0, 14]),
    },
    // ---- Math lengths and client misbehaviour ----
    PkaCase {
        name: "math length 0",
        op: TestOp::Math(SupportedOp::Addition, 0),
        a: &[],
        b: &[],
        c: &[],
        chunk: 64,
        expect: Err(ErrorCode::SIZE),
    },
    PkaCase {
        name: "math length 521",
        op: TestOp::Math(SupportedOp::Addition, 521),
        a: &[],
        b: &[],
        c: &[],
        chunk: 64,
        expect: Err(ErrorCode::SIZE),
    },
    PkaCase {
        name: "math input error",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: M241,
        b: &[0, 0, 0, 1],
        c: &[0, 0, 0, 1],
        chunk: FAIL_INPUT,
        expect: Err(ErrorCode::CANCEL),
    },
    PkaCase {
        name: "math output error",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: M241,
        b: &[0, 0, 0, 1],
        c: &[0, 0, 0, 1],
        chunk: FAIL_OUTPUT,
        expect: Err(ErrorCode::CANCEL),
    },
    PkaCase {
        name: "math input overcount",
        op: TestOp::Math(SupportedOp::Addition, 4),
        a: M241,
        b: &[0, 0, 0, 1],
        c: &[0, 0, 0, 1],
        chunk: OVERCOUNT_INPUT,
        expect: Err(ErrorCode::SIZE),
    },
    PkaCase {
        name: "math output zero count",
        op: TestOp::Math(SupportedOp::Multiplication, 4),
        a: M241,
        b: &[0, 0, 0, 2],
        c: &[0, 0, 0, 3],
        chunk: ZERO_OUTPUT,
        expect: Err(ErrorCode::SIZE),
    },
    // ---- No inverse: the HIL requires INVAL (last, as the driver may not handle it yet) ----
    PkaCase {
        name: "math 0^-1 mod 241 chunk 1 (no inverse)",
        op: TestOp::Math(SupportedOp::Inverse, 4),
        a: M241,
        b: &[0, 0, 0, 0],
        c: &[],
        chunk: 1,
        expect: Err(ErrorCode::INVAL),
    },
    PkaCase {
        name: "math 8-byte 0^-1 mod 241 (no inverse)",
        op: TestOp::Math(SupportedOp::Inverse, 8),
        a: &M241_8,
        b: &[0; 8],
        c: &[],
        chunk: 64,
        expect: Err(ErrorCode::INVAL),
    },
    PkaCase {
        name: "math 32-byte 0^-1 mod p (no inverse)",
        op: TestOp::Math(SupportedOp::Inverse, 32),
        a: &NistP256Constants::P,
        b: &[0; 32],
        c: &[],
        chunk: 64,
        expect: Err(ErrorCode::INVAL),
    },
    PkaCase {
        name: "math 0^-1 mod 241 (no inverse)",
        op: TestOp::Math(SupportedOp::Inverse, 4),
        a: M241,
        b: &[0, 0, 0, 0],
        c: &[],
        chunk: 64,
        expect: Err(ErrorCode::INVAL),
    },
];

/// Runs [`PKA_CASES`] one after another, printing each result.
struct PkaTest {
    pka: &'static Pka<'static>,
    index: Cell<usize>,
    /// Read positions in `a`, `b` and `c` of the current case.
    pos: [Cell<usize>; 3],
    out: [Cell<u8>; 64],
    out_pos: Cell<usize>,
    passed: Cell<usize>,
}

impl PkaTest {
    fn new(pka: &'static Pka<'static>) -> Self {
        PkaTest {
            pka,
            index: Cell::new(0),
            pos: [const { Cell::new(0) }; 3],
            out: [const { Cell::new(0) }; 64],
            out_pos: Cell::new(0),
            passed: Cell::new(0),
        }
    }

    fn case(&self) -> &'static PkaCase {
        &PKA_CASES[self.index.get()]
    }

    fn start(&self) {
        self.run_from(0);
        // The first case is now pending, so a second request must be refused.
        let busy = EccCrypto::scalar_multiplication(self.pka);
        debug!(
            "PKA test busy: {}",
            if busy == Err(ErrorCode::BUSY) {
                "PASS"
            } else {
                "FAIL"
            }
        );
    }

    fn run_from(&self, mut i: usize) {
        while let Some(case) = PKA_CASES.get(i) {
            self.index.set(i);
            self.pos.iter().for_each(|p| p.set(0));
            self.out.iter().for_each(|b| b.set(0));
            self.out_pos.set(0);
            let started = match case.op {
                TestOp::EccAdd => EccCrypto::point_addition(self.pka),
                TestOp::EccMul => EccCrypto::scalar_multiplication(self.pka),
                TestOp::EccVerify => VerifyEccPoint::verify_point(self.pka),
                TestOp::Math(op, len) => ModularArithmetic::start_computation(self.pka, len, op),
            };
            match started {
                Ok(()) => return,
                Err(e) => self.check(Err(e)),
            }
            i += 1;
        }
        debug!(
            "PKA tests: {}/{} passed",
            self.passed.get(),
            PKA_CASES.len()
        );
    }

    fn check(&self, result: Result<(), ErrorCode>) {
        let case = self.case();
        let ok = match (case.expect, result) {
            (Ok(want), Ok(())) => {
                self.out_pos.get() == want.len()
                    && self.out.iter().zip(want).all(|(got, &w)| got.get() == w)
            }
            (Err(want), Err(got)) => want == got,
            _ => false,
        };
        if ok {
            self.passed.set(self.passed.get() + 1);
            debug!("PKA test {}: PASS", case.name);
        } else {
            let mut got = [0u8; 64];
            self.out
                .iter()
                .zip(&mut got)
                .for_each(|(c, g)| *g = c.get());
            debug!(
                "PKA test {}: FAIL ({:?}, out {:02x?})",
                case.name,
                result,
                &got[..self.out_pos.get()]
            );
        }
    }

    fn feed(
        &self,
        slot: usize,
        data: &[u8],
        read: impl FnOnce(&[u8]) -> usize,
    ) -> Result<usize, ErrorCode> {
        let chunk = self.case().chunk;
        if chunk == FAIL_INPUT {
            return Err(ErrorCode::CANCEL);
        }
        let pos = &self.pos[slot];
        let start = pos.get();
        let step = if chunk >= FAIL_INPUT { 64 } else { chunk };
        let end = (start + step).min(data.len());
        let n = read(&data[start..end]);
        pos.set(start + n);
        Ok(if chunk == OVERCOUNT_INPUT { n + 1 } else { n })
    }

    fn drain(&self, write: impl FnOnce(&[Cell<u8>]) -> usize) -> Result<usize, ErrorCode> {
        let chunk = self.case().chunk;
        match chunk {
            FAIL_OUTPUT => return Err(ErrorCode::CANCEL),
            ZERO_OUTPUT => return Ok(0),
            _ => {}
        }
        let start = self.out_pos.get();
        let step = if chunk >= FAIL_INPUT { 64 } else { chunk };
        let end = (start + step).min(self.out.len());
        let n = write(&self.out[start..end]);
        self.out_pos.set(start + n);
        Ok(n)
    }

    fn done(&self, result: Result<(), ErrorCode>) {
        self.check(result);
        self.run_from(self.index.get() + 1);
    }
}

impl EccClient<P_256_P_SIZE, NistP256Constants, Pka<'static>> for PkaTest {
    fn read_scalar(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.feed(0, self.case().a, |d| EccSink::read(sink, d))
    }
    fn read_point(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.feed(1, self.case().b, |d| EccSink::read(sink, d))
    }
    fn read_second_point(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.feed(2, self.case().c, |d| EccSink::read(sink, d))
    }
    fn write_point(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.drain(|d| EccSink::write(sink, d))
    }
    fn operation_done(&self, result: Result<(), ErrorCode>) {
        self.done(result);
    }
}

impl MathClient<SupportedOp, Pka<'static>> for PkaTest {
    fn read_modulus(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.feed(0, self.case().a, |d| MathSink::read(sink, d))
    }
    fn read_number(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.feed(1, self.case().b, |d| MathSink::read(sink, d))
    }
    fn read_second_number(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.feed(2, self.case().c, |d| MathSink::read(sink, d))
    }
    fn write_number(&self, sink: &Pka<'static>) -> Result<usize, ErrorCode> {
        self.drain(|d| MathSink::write(sink, d))
    }
    fn computation_completed(&self, result: Result<(), ErrorCode>) {
        self.done(result);
    }
}

extern "C" {
    static _sappmem: u8;
    static _eappmem: u8;
}

const NUM_PROCS: usize = 0;

type GpioHw = stm32u545::gpio::Pin<'static>;
type ChipHw =
    stm32u545::chip::Stm32u5xx<'static, stm32u545::chip::Stm32u5xxDefaultPeripherals<'static>>;
type ProcessPrinterInUse = capsules_system::process_printer::ProcessPrinterText;
type SchedulerTimerInUse = cortexm33::systick::SysTick<cortexm33::systick::FixedMhz<16>>;

type GpioDriver = components::gpio::GpioComponentType<GpioHw>;

static PANIC_RESOURCES: SingleThreadValue<PanicResources<ChipHw, ProcessPrinterInUse>> =
    SingleThreadValue::new();

/// The USART the panic handler in io.rs writes to, which is the one the console
/// uses.
const PANIC_USART: StaticRef<UsartRegisters> = USART1_BASE;

kernel::stack_size! {0x2000}

struct NucleoU545RE {
    console: &'static capsules_core::console::Console<'static>,
    scheduler: &'static components::sched::round_robin::RoundRobinComponentType,
    systick: SchedulerTimerInUse,
    led: &'static capsules_core::led::LedDriver<
        'static,
        kernel::hil::led::LedHigh<'static, stm32u545::gpio::Pin<'static>>,
        1,
    >,
    button: &'static capsules_core::button::Button<'static, stm32u545::gpio::Pin<'static>>,
    alarm: &'static capsules_core::alarm::AlarmDriver<
        'static,
        capsules_core::virtualizers::virtual_alarm::VirtualMuxAlarm<
            'static,
            stm32u545::tim::Tim2<'static>,
        >,
    >,
    pwm: &'static capsules_extra::pwm::Pwm<'static, 1>,
    adc: &'static capsules_core::adc::AdcVirtualized<'static>,
    dac: &'static capsules_extra::dac::Dac<'static>,
    gpio: &'static GpioDriver,
    crc: &'static capsules_extra::crc::CrcDriver<'static, stm32u545::crc::CRC<'static>>,
    hash: &'static capsules_crypto::digest::DigestDriver<
        stm32u545::hash::hash::Hash<'static>,
        stm32u545::hash::hash::Hash<'static>,
        stm32u545::hash::hash::Hash<'static>,
        stm32u545::hash::hash::Hash<'static>,
    >,
    aes: &'static capsules_extra::symmetric_encryption::aes::AesDriver<
        'static,
        stm32u545::aes::ecb::Aes<'static, AES256>,
        AES256,
    >,
    spi: &'static capsules_core::spi_controller::Spi<
        'static,
        capsules_core::virtualizers::virtual_spi::VirtualSpiMasterDevice<
            'static,
            stm32u545::spi::Spi<'static>,
        >,
    >,
    i2c: &'static capsules_core::i2c_master::I2CMasterDriver<'static, stm32u545::i2c::I2c<'static>>,
    date_time:
        &'static capsules_extra::date_time::DateTimeCapsule<'static, stm32u545::rtc::Rtc<'static>>,
}

impl SyscallDriverLookup for NucleoU545RE {
    fn with_driver<F, R>(&self, driver_num: usize, f: F) -> R
    where
        F: FnOnce(Option<&dyn kernel::syscall::SyscallDriver>) -> R,
    {
        match driver_num {
            capsules_core::console::DRIVER_NUM => f(Some(self.console)),
            capsules_core::led::DRIVER_NUM => f(Some(self.led)),
            capsules_core::button::DRIVER_NUM => f(Some(self.button)),
            capsules_core::alarm::DRIVER_NUM => f(Some(self.alarm)),
            capsules_extra::pwm::DRIVER_NUM => f(Some(self.pwm)),
            capsules_core::adc::DRIVER_NUM => f(Some(self.adc)),
            capsules_extra::dac::DRIVER_NUM => f(Some(self.dac)),
            capsules_core::gpio::DRIVER_NUM => f(Some(self.gpio)),
            capsules_extra::crc::DRIVER_NUM => f(Some(self.crc)),
            capsules_crypto::digest::DRIVER_NUM => f(Some(self.hash)),
            capsules_extra::symmetric_encryption::aes::DRIVER_NUM => f(Some(self.aes)),
            capsules_core::spi_controller::DRIVER_NUM => f(Some(self.spi)),
            capsules_core::i2c_master::DRIVER_NUM => f(Some(self.i2c)),
            capsules_extra::date_time::DRIVER_NUM => f(Some(self.date_time)),
            _ => f(None),
        }
    }
}

impl KernelResources<ChipHw> for NucleoU545RE {
    type SyscallDriverLookup = Self;
    type SyscallFilter = ();
    type ProcessFault = ();
    type Scheduler = components::sched::round_robin::RoundRobinComponentType;
    type SchedulerTimer = SchedulerTimerInUse;
    type WatchDog = ();
    type ContextSwitchCallback = ();

    fn syscall_driver_lookup(&self) -> &Self::SyscallDriverLookup {
        self
    }
    fn syscall_filter(&self) -> &Self::SyscallFilter {
        &()
    }
    fn process_fault(&self) -> &Self::ProcessFault {
        &()
    }
    fn scheduler(&self) -> &Self::Scheduler {
        self.scheduler
    }
    fn scheduler_timer(&self) -> &Self::SchedulerTimer {
        &self.systick
    }
    fn watchdog(&self) -> &Self::WatchDog {
        &()
    }
    fn context_switch_callback(&self) -> &Self::ContextSwitchCallback {
        &()
    }
}

/// Helper function for board-specific pin muxing
unsafe fn set_pin_primary_functions(periphs: &stm32u545::chip::Stm32u5xxDefaultPeripherals) {
    use kernel::hil::gpio::Configure;

    // USART1 Pins (PA9/10)
    let pin9 = periphs.gpio_a.pin(PinId::Pin09);
    let pin10 = periphs.gpio_a.pin(PinId::Pin10);
    pin9.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    pin9.set_alternate_function(7);
    pin9.set_speed_high();
    pin10.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    pin10.set_alternate_function(7);
    pin10.set_speed_high();

    // I2C1 Pins (PB6/PB7)
    //
    // Both pins are supposed to be open-drain
    //      SCL for multi-master
    //      SDA (intrinsically) such that the slave can use it as well
    // Both pins are supposed to have AF4 as alternate function
    //      as written in the STM32U5 Datasheet, Chapter 4.3 or page 138
    // I2C specification states that both pins should be pulled up
    //
    // And in order to make I2C Fast-mode Plus work, we need to set them as high speed
    //
    // As for the choice of pin assigments, I want to keep the implementation
    // consistent with the silkscreen on the board.
    let pin_scl = periphs.gpio_b.pin(PinId::Pin06);
    let pin_sda = periphs.gpio_b.pin(PinId::Pin07);

    pin_scl.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    pin_scl.set_alternate_function(4);
    pin_scl.set_open_drain();
    pin_scl.set_floating_state(kernel::hil::gpio::FloatingState::PullUp);
    pin_scl.set_speed_high();

    pin_sda.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    pin_sda.set_alternate_function(4);
    pin_sda.set_open_drain();
    pin_sda.set_floating_state(kernel::hil::gpio::FloatingState::PullUp);
    pin_sda.set_speed_high();

    // Warning: PA5 is shared between SPI_CLOCK and the builtin LED.
    // By default we route SPI_CLOCK to PB3 to keep the LED functionality
    // To use PA5 for SPI instead, swap the commented blocks below

    // Default Config
    // LED Pin (PA5)
    periphs.gpio_a.pin(PinId::Pin05).make_output();

    // SPI_CLOCK (PB3)
    let spi1_sck = periphs.gpio_b.pin(PinId::Pin03);
    spi1_sck.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    spi1_sck.set_alternate_function(5);
    spi1_sck.set_speed_high();

    // Alternative Config
    // SPI_CLOCK (PA5) and no LED support
    // let spi1_sck = periphs.gpio_a.pin(PinId::Pin05);
    // spi1_sck.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    // spi1_sck.set_alternate_function(5);
    // spi1_sck.set_speed_high();

    // SPI_MISO (PA6)
    let spi1_miso = periphs.gpio_a.pin(PinId::Pin06);
    spi1_miso.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    spi1_miso.set_alternate_function(5);
    spi1_miso.set_speed_high();

    // SPI_MOSI (PA7)
    let spi1_mosi = periphs.gpio_a.pin(PinId::Pin07);
    spi1_mosi.set_mode(stm32u545::gpio::Mode::AlternateFunction);
    spi1_mosi.set_alternate_function(5);
    spi1_mosi.set_speed_high();

    // SPI1_CS (PC9)
    let spi1_cs = periphs.gpio_c.pin(PinId::Pin09);
    spi1_cs.set_mode(stm32u545::gpio::Mode::Output);
    spi1_cs.set_speed_high();

    // Button Pin (PC13) - Hardware is Active High
    let btn = periphs.gpio_c.pin(PinId::Pin13);
    btn.make_input();
    btn.set_floating_state(kernel::hil::gpio::FloatingState::PullDown);

    // Arduino A0 (PA_0 = ADC1_IN5 - Channel5)
    periphs
        .gpio_a
        .pin(PinId::Pin00)
        .set_mode(stm32u545::gpio::Mode::Analog);
    // Arduino A1 (PA_1 = ADC1_IN6 - Channel6)
    periphs
        .gpio_a
        .pin(PinId::Pin01)
        .set_mode(stm32u545::gpio::Mode::Analog);
    //DAC pin (PA4) A2 on the board
    periphs
        .gpio_a
        .pin(PinId::Pin04)
        .set_mode(stm32u545::gpio::Mode::Analog);
    // Arduino A3 (PB_0 = ADC1_IN15 - Channel15)
    periphs
        .gpio_b
        .pin(PinId::Pin00)
        .set_mode(stm32u545::gpio::Mode::Analog);
    // Arduino A4 (PC_1 = ADC1_IN2 - Channel2)
    periphs
        .gpio_c
        .pin(PinId::Pin01)
        .set_mode(stm32u545::gpio::Mode::Analog);
    // Arduino A5 (PC_0 = ADC1_IN1 - Channel1)
    periphs
        .gpio_c
        .pin(PinId::Pin00)
        .set_mode(stm32u545::gpio::Mode::Analog);
}

#[inline(never)]
#[allow(clippy::large_stack_arrays)]
unsafe fn start() -> (
    &'static kernel::Kernel,
    &'static NucleoU545RE,
    &'static ChipHw,
) {
    ChipHw::init();

    kernel::deferred_call::initialize_deferred_call_state::<
        <ChipHw as kernel::platform::chip::Chip>::ThreadIdProvider,
    >();

    let _ = PANIC_RESOURCES
        .bind_to_thread::<<ChipHw as kernel::platform::chip::Chip>::ThreadIdProvider>(
            PanicResources::new(),
        );

    // Create individual drivers
    let exti = static_init!(
        stm32u545::exti::Exti<'static>,
        stm32u545::exti::Exti::new(stm32u545::exti::EXTI_BASE)
    );

    let dma1 = static_init!(
        stm32u545::dma::Dma,
        stm32u545::dma::Dma::new(stm32u545::dma::DMA1_BASE)
    );

    // Create the peripheral bundle
    let periphs = static_init!(
        stm32u545::chip::Stm32u5xxDefaultPeripherals<'static>,
        stm32u545::chip::Stm32u5xxDefaultPeripherals::new(exti, dma1)
    );

    // Initialize wiring (DMA, clocks)
    // This can only fail if the `RccConfig` inside is intentionally modified to be incorrect (as explained in the function's doc comment)
    let _ = periphs.init(None);

    // Start the TIM2 timer, used for alarms
    // This can only fail if `set_clocks` was not called for `tim2` yet, but it's not the case, since it's done in `periphs.init()`
    let _ = periphs.tim2.start();

    // Board specific wiring
    set_pin_primary_functions(periphs);

    // Create the TRNG peripheral
    let trng = static_init!(
        stm32u545::rng::Trng<'static>,
        stm32u545::rng::Trng::new(stm32u545::rng::RNG_BASE)
    );
    // Note: TRNG clock routing is enabled in the RCC in `periphs.init()` above
    trng.init();

    // Kernel and Muxes
    let processes = components::process_array::ProcessArrayComponent::new()
        .finalize(components::process_array_component_static!(NUM_PROCS));

    PANIC_RESOURCES.get().map(|resources| {
        resources.processes.put(processes.as_slice());
    });

    let board_kernel = static_init!(kernel::Kernel, kernel::Kernel::new(processes.as_slice()));

    let uart_mux = components::console::UartMuxComponent::new(&periphs.usart1, 115200)
        .finalize(components::uart_mux_component_static!());

    let spi_mux = components::spi::SpiMuxComponent::new(&periphs.spi1)
        .finalize(components::spi_mux_component_static!(stm32u545::spi::Spi));

    let alarm_mux = components::alarm::AlarmMuxComponent::new(&periphs.tim2).finalize(
        components::alarm_mux_component_static!(stm32u545::tim::Tim2),
    );

    // Capsules
    let console = components::console::ConsoleComponent::new(
        board_kernel,
        capsules_core::console::DRIVER_NUM,
        uart_mux,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::console_component_static!());

    components::debug_writer::DebugWriterComponent::new::<
        <ChipHw as kernel::platform::chip::Chip>::ThreadIdProvider,
    >(
        uart_mux,
        create_capability!(capabilities::SetDebugWriterCapability),
    )
    .finalize(components::debug_writer_component_static!());

    kernel::create_typed_capability!(process_console_cap, ProcessConsoleCap:
        kernel::capabilities::ProcessManagementCapability,
        kernel::capabilities::ProcessStartCapability
    );
    let aes_driver = components::aes::AesDriverComponent::new(
        board_kernel,
        capsules_extra::symmetric_encryption::aes::DRIVER_NUM,
        &periphs.aes,
        create_capability!(MemoryAllocationCapability),
    )
    .finalize(components::aes_driver_component_static!(
        stm32u545::aes::ecb::Aes<'static, AES256>,
        AES256
    ));

    let process_printer = components::process_printer::ProcessPrinterTextComponent::new()
        .finalize(components::process_printer_text_component_static!());

    PANIC_RESOURCES.get().map(|resources| {
        resources.printer.put(process_printer);
    });

    let process_console = components::process_console::ProcessConsoleComponent::new(
        board_kernel,
        uart_mux,
        alarm_mux,
        process_printer,
        None,
        process_console_cap,
    )
    .finalize(components::process_console_component_static!(
        stm32u545::tim::Tim2,
        ProcessConsoleCap
    ));
    let _ = process_console.start();

    let alarm = components::alarm::AlarmDriverComponent::new(
        board_kernel,
        capsules_core::alarm::DRIVER_NUM,
        alarm_mux,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::alarm_component_static!(stm32u545::tim::Tim2));

    let date_time = components::date_time::DateTimeComponent::new(
        board_kernel,
        capsules_extra::date_time::DRIVER_NUM,
        &periphs.rtc,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::date_time_component_static!(
        stm32u545::rtc::Rtc<'static>
    ));

    let led_pin = static_init!(stm32u545::gpio::Pin, periphs.gpio_a.pin(PinId::Pin05));
    let led = components::led::LedsComponent::new().finalize(components::led_component_static!(
        kernel::hil::led::LedHigh<'static, stm32u545::gpio::Pin>,
        kernel::hil::led::LedHigh::new(led_pin)
    ));

    let spi_cs = static_init!(
        stm32u545::gpio::Pin<'static>,
        periphs.gpio_c.pin(PinId::Pin09)
    );

    spi_cs.make_output();
    spi_cs.set();

    let spi = components::spi::SpiSyscallComponent::new(
        board_kernel,
        spi_mux,
        spi_cs,
        capsules_core::spi_controller::DRIVER_NUM,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::spi_syscall_component_static!(
        stm32u545::spi::Spi<'static>
    ));

    let button = components::button::ButtonComponent::new(
        board_kernel,
        capsules_core::button::DRIVER_NUM,
        components::button_component_helper!(
            stm32u545::gpio::Pin,
            (
                static_init!(stm32u545::gpio::Pin, periphs.gpio_c.pin(PinId::Pin13)),
                kernel::hil::gpio::ActivationMode::ActiveHigh,
                kernel::hil::gpio::FloatingState::PullDown
            )
        ),
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::button_component_static!(stm32u545::gpio::Pin));

    let pwm_pin = static_init!(stm32u545::gpio::Pin, periphs.gpio_b.pin(PinId::Pin04));

    let tim3_pwm_pin = static_init!(
        stm32u545::tim::PwmPin<'static>,
        stm32u545::tim::PwmPin::new(&periphs.tim3, pwm_pin),
    );

    let pwm = components::pwm::PwmDriverComponent::new(
        board_kernel,
        capsules_extra::pwm::DRIVER_NUM,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::pwm_driver_component_helper!(tim3_pwm_pin));

    let adc_mux = components::adc::AdcMuxComponent::new(&periphs.adc1)
        .finalize(components::adc_mux_component_static!(stm32u545::adc::Adc));

    // Register the ADC channels in the same order as Arduino pins A0-A5
    let adc1_channel_5 =
        components::adc::AdcComponent::new(adc_mux, stm32u545::adc::Channel::Channel5)
            .finalize(components::adc_component_static!(stm32u545::adc::Adc));
    let adc1_channel_6 =
        components::adc::AdcComponent::new(adc_mux, stm32u545::adc::Channel::Channel6)
            .finalize(components::adc_component_static!(stm32u545::adc::Adc));
    let adc1_channel_9 =
        components::adc::AdcComponent::new(adc_mux, stm32u545::adc::Channel::Channel9)
            .finalize(components::adc_component_static!(stm32u545::adc::Adc));
    let adc1_channel_15 =
        components::adc::AdcComponent::new(adc_mux, stm32u545::adc::Channel::Channel15)
            .finalize(components::adc_component_static!(stm32u545::adc::Adc));
    let adc1_channel_2 =
        components::adc::AdcComponent::new(adc_mux, stm32u545::adc::Channel::Channel2)
            .finalize(components::adc_component_static!(stm32u545::adc::Adc));
    let adc1_channel_1 =
        components::adc::AdcComponent::new(adc_mux, stm32u545::adc::Channel::Channel1)
            .finalize(components::adc_component_static!(stm32u545::adc::Adc));

    // Applications will see 6 ADC channels available, with index 0-5 corresponding directly to Arduino pins A0-A5
    let adc_syscall = components::adc::AdcVirtualComponent::new(
        board_kernel,
        capsules_core::adc::DRIVER_NUM,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::adc_syscall_component_helper!(
        adc1_channel_5,
        adc1_channel_6,
        adc1_channel_9,
        adc1_channel_15,
        adc1_channel_2,
        adc1_channel_1,
    ));

    let dac = components::dac::DacComponent::new(&periphs.dac)
        .finalize(components::dac_component_static!());

    let gpio = components::gpio::GpioComponent::new(
        board_kernel,
        capsules_core::gpio::DRIVER_NUM,
        components::gpio_component_helper_owned!(
            GpioHw,
            // Digital pins
            0 => periphs.gpio_a.pin(PinId::Pin03), // D0
            1 => periphs.gpio_a.pin(PinId::Pin02), // D1
            2 => periphs.gpio_c.pin(PinId::Pin08), // D2
            // D3 is used for SPI clock
            // 3 => periphs.gpio_b.pin(PinId::Pin03), // D3
            4 => periphs.gpio_b.pin(PinId::Pin05), // D4
            // D4 is used for PWM
            // 5 => periphs.gpio_b.pin(PinId::Pin04), // D5
            6 => periphs.gpio_b.pin(PinId::Pin10), // D6
            7 => periphs.gpio_a.pin(PinId::Pin08), // D7
            8 => periphs.gpio_c.pin(PinId::Pin07), // D8
            9 => periphs.gpio_c.pin(PinId::Pin06), // D9
            // D10 - D12 are used for SPI
            // 10 => periphs.gpio_c.pin(PinId::Pin09), // D10
            // 11 => periphs.gpio_a.pin(PinId::Pin07), // D11
            // 12 => periphs.gpio_a.pin(PinId::Pin06), // D12
            // D13 is used for the LD2
            // 13 => periphs.gpio_a.pin(PinId::Pin05), // D13
            // Pins 14 and 15 are used by I2C
            // 14 => periphs.gpio_b.pin(PinId::Pin07), // D14
            // 15 => periphs.gpio_b.pin(PinId::Pin06), // D15

            // Analog pins are used by ADC
            // 16 => periphs.gpio_a.pin(PinId::Pin00), // A0
            // 17 => periphs.gpio_a.pin(PinId::Pin01), // A1
            // 18 => periphs.gpio_a.pin(PinId::Pin04), // A2
            // 19 => periphs.gpio_b.pin(PinId::Pin00), // A3
            // 20 => periphs.gpio_c.pin(PinId::Pin01), // A4
            // 21 => periphs.gpio_c.pin(PinId::Pin00), // A5

            // ST Morpho-only GPIO pins (no D/A aliases)
            22 => periphs.gpio_c.pin(PinId::Pin10), // CN7 pin 1
            23 => periphs.gpio_c.pin(PinId::Pin11), // CN7 pin 2
            24 => periphs.gpio_c.pin(PinId::Pin12), // CN7 pin 3
            25 => periphs.gpio_a.pin(PinId::Pin15), // CN7 pin 17
            26 => periphs.gpio_c.pin(PinId::Pin03), // CN7 pin 37
        ),
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::gpio_component_static!(GpioHw));

    // Mutex for the hashing peripheral
    let hash_mutex = components::driver_mutex::DriverMutexComponent::new(&periphs.hash).finalize(
        components::driver_mutex_component_static!(stm32u545::hash::hash::Hash<'static>, 4),
    );

    // Hash capsule
    let Ok(hash) = components::crypto::digest::DigestComponent::new(
        board_kernel,
        capsules_crypto::digest::DRIVER_NUM,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .with_md5(hash_mutex)
    .with_sha1(hash_mutex)
    .with_sha224(hash_mutex)
    .with_sha256(hash_mutex)
    .finalize(components::digest_component_static!(
        md5: stm32u545::hash::hash::Hash<'static>,
        sha1: stm32u545::hash::hash::Hash<'static>,
        sha224: stm32u545::hash::hash::Hash<'static>,
        sha256: stm32u545::hash::hash::Hash<'static>,
    )) else {
        panic!("Failed to instantiate a digest capsule");
    };

    let crc = components::crc::CrcComponent::new(
        board_kernel,
        capsules_extra::crc::DRIVER_NUM,
        &periphs.crc,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::crc_component_static!(
        stm32u545::crc::CRC<'static>
    ));

    let i2c = components::i2c::I2CMasterDriverComponent::new(
        board_kernel,
        capsules_core::i2c_master::DRIVER_NUM,
        &periphs.i2c1,
        create_capability!(capabilities::MemoryAllocationCapability),
    )
    .finalize(components::i2c_master_driver_component_static!(
        stm32u545::i2c::I2c
    ));

    // Platform and Interrupts
    let platform = static_init!(
        NucleoU545RE,
        NucleoU545RE {
            console,
            scheduler: components::sched::round_robin::RoundRobinComponent::new(processes)
                .finalize(components::round_robin_component_static!(NUM_PROCS)),
            systick: SchedulerTimerInUse::new_fixed_mhz(),
            led,
            i2c,
            button,
            alarm,
            pwm,
            adc: adc_syscall,
            dac,
            gpio,
            crc,
            hash,
            aes: aes_driver,
            spi,
            date_time,
        }
    );

    let chip = static_init!(
        stm32u545::chip::Stm32u5xx<stm32u545::chip::Stm32u5xxDefaultPeripherals>,
        stm32u545::chip::Stm32u5xx::new(periphs)
    );

    PANIC_RESOURCES.get().map(|resources| {
        resources.chip.put(chip);
    });

    // PKA tests: results are printed from the kernel loop.
    let pka_test = static_init!(PkaTest, PkaTest::new(&periphs.pka));
    EccCrypto::set_client(&periphs.pka, pka_test);
    ModularArithmetic::set_client(&periphs.pka, pka_test);
    pka_test.start();

    // Symbols for linker
    extern "C" {
        /// Beginning of the ROM region containing app images.
        static _sapps: u8;
        /// End of the ROM region containing app images.
        static _eapps: u8;
        /// Beginning of the RAM region for app memory.
        static mut _sappmem: u8;
        /// End of the RAM region for app memory.
        static _eappmem: u8;
    }

    // Load processes
    let app_flash = core::slice::from_raw_parts(
        core::ptr::addr_of!(_sapps),
        core::ptr::addr_of!(_eapps) as usize - core::ptr::addr_of!(_sapps) as usize,
    );

    let app_memory = core::slice::from_raw_parts_mut(
        core::ptr::addr_of_mut!(_sappmem),
        core::ptr::addr_of!(_eappmem) as usize - core::ptr::addr_of!(_sappmem) as usize,
    );

    let _ = kernel::process::load_processes(
        board_kernel,
        chip,
        app_flash,
        app_memory,
        &capsules_system::process_policies::PanicFaultPolicy {},
        &create_capability!(capabilities::ProcessManagementCapability),
    );

    (board_kernel, platform, chip)
}

/// # Safety
///
/// ## `no_mangle`
///
/// We use `main` as a symbol in the arch crate's initialization routine to jump
/// here. We guarantee no other symbol has the same name.
///
/// Note: this requires a global/uniqueness guarantee.
/// See <https://github.com/tock/tock/issues/5250>.
#[unsafe(no_mangle)]
pub unsafe fn main() {
    let main_loop_capability = create_capability!(capabilities::MainLoopCapability);

    let (board_kernel, platform, chip) = start();

    debug!("Initialization complete. Entering main loop");

    // Hand over control to the Tock Kernel Loop
    board_kernel.kernel_loop::<NucleoU545RE, ChipHw, { NUM_PROCS as u8 }>(
        platform,
        chip,
        None,
        &main_loop_capability,
    );
}
