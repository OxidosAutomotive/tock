// Licensed under the Apache License, Version 2.0 or the MIT License.
// SPDX-License-Identifier: Apache-2.0 OR MIT
// Copyright Tock Contributors 2026.

//! Userspace HMAC computation using mutex-protected HMAC peripherals.
//!
//! Read-only allow 0 contains the key and read-only allow 1 contains the entire
//! message; read-write allow 0 receives the HMAC. Command 0 checks driver
//! presence. Command 1 starts an HMAC computation, with argument 0 selecting
//! the underlying digest [`Algorithm`] (same numbering as the digest capsule)
//! and argument 1 unused. Subscribe 0 reports `(status, hmac_length, 0)`, with
//! status 0 on success and an ErrorCode on failure; hmac_length is zero on
//! failure. A synchronous command error does not produce an upcall.
//!
//! One request may be outstanding across all processes, including time waiting
//! for a peripheral mutex. Other requests return BUSY. Unknown or unconfigured
//! algorithms return NOSUPPORT. A short output buffer returns SIZE. Empty
//! messages and keys are passed through to the peripheral, which decides
//! whether it supports them; key length limits are likewise left to the
//! peripheral. Applications must keep all allows and their contents unchanged
//! until completion; key and message are read incrementally, not snapshotted.
//! The key may be read up to [`Hmac::NUM_KEY_READS`] times per operation, as
//! the peripheral requires. Buffer access is checked again at every callback,
//! and process exit releases the mutex when the peripheral finishes.

use core::cell::Cell;

use capsules_core::driver;
use capsules_core::driver_mutex::{
    DriverMutex, DriverMutexAny, DriverMutexClient, DriverMutexHandle, DriverMutexRef,
};
use kernel::errorcode::into_statuscode;
use kernel::grant::{AllowRoCount, AllowRwCount, Grant, UpcallCount};
use kernel::hil::crypto::ReadByte;
use kernel::hil::crypto::digest::{
    DigestAlgorithm, Md5, Sha1, Sha3_224, Sha3_256, Sha3_384, Sha3_512, Sha224, Sha256, Sha384,
    Sha512, Sha512_224, Sha512_256, Sm3,
};
use kernel::hil::crypto::hmac::{Hmac, HmacClient, HmacSink};
use kernel::processbuffer::{ReadableProcessBuffer, WriteableProcessBuffer};
use kernel::syscall::{CommandReturn, SyscallDriver};
use kernel::utilities::cells::{MapCell, OptionalCell};
use kernel::{ErrorCode, ProcessId};

pub use crate::digest::Algorithm;

/// Default type for an algorithm that has no peripheral configured.
pub enum UnavailableHmac {}

impl HmacSink for UnavailableHmac {
    fn absorb<B: ReadByte>(&self, _data: &[B]) -> usize {
        0
    }
}

impl<AlgorithmType: DigestAlgorithm> Hmac<AlgorithmType> for UnavailableHmac {
    type Sink = Self;

    const NUM_KEY_READS: usize = 0;

    fn authorize(&self, _data_len: usize, _key_len: usize) -> Result<(), ErrorCode> {
        Err(ErrorCode::NOSUPPORT)
    }

    fn set_client(&self, _client: &'static dyn HmacClient<AlgorithmType, Self>) {}
}

/// Syscall driver number.
pub const DRIVER_NUM: usize = driver::NUM::Hmac as usize;

/// Upcalls for HMAC operations completing.
mod upcall {
    pub const DONE: usize = 0;
    pub const COUNT: u8 = 1;
}

/// Ids for read-only allow buffers
mod ro_allow {
    pub const KEY: usize = 0;
    pub const INPUT: usize = 1;
    /// The number of allow buffers the kernel stores for this grant
    pub const COUNT: u8 = 2;
}

/// Ids for read-write allow buffers
mod rw_allow {
    pub const OUTPUT: usize = 0;
    /// The number of allow buffers the kernel stores for this grant
    pub const COUNT: u8 = 1;
}

/// Key and input allows, one output allow, and one completion upcall per process.
pub type HmacGrant = Grant<
    (),
    UpcallCount<{ upcall::COUNT }>,
    AllowRoCount<{ ro_allow::COUNT }>,
    AllowRwCount<{ rw_allow::COUNT }>,
>;

struct Slot<Driver: 'static> {
    mutex: Option<&'static DriverMutex<Driver>>,
    handle: OptionalCell<DriverMutexHandle>,
}

impl<Driver> Slot<Driver> {
    fn new(mutex: Option<&'static DriverMutex<Driver>>) -> Self {
        Self {
            mutex,
            handle: OptionalCell::empty(),
        }
    }

    fn register(&self, client: &'static dyn DriverMutexClient) -> Result<(), ErrorCode> {
        if let Some(mutex) = self.mutex {
            self.handle
                .set(mutex.add_client(client).ok_or(ErrorCode::NOMEM)?);
        }
        Ok(())
    }

    fn request(&self) -> Result<(), ErrorCode> {
        self.mutex
            .ok_or(ErrorCode::NOSUPPORT)?
            .request(self.handle.get().ok_or(ErrorCode::RESERVE)?)
    }
}

#[derive(Clone, Copy)]
struct Request {
    processid: ProcessId,
    algorithm: Algorithm,
    input_len: usize,
    input_offset: usize,
    key_len: usize,
    key_offset: usize,
    key_reads_left: usize,
    written: bool,
}

enum ActiveDriver<
    Md5Driver: Hmac<Md5> + 'static,
    Sha1Driver: Hmac<Sha1> + 'static,
    Sha224Driver: Hmac<Sha224> + 'static,
    Sha256Driver: Hmac<Sha256> + 'static,
    Sha384Driver: Hmac<Sha384> + 'static,
    Sha512_224Driver: Hmac<Sha512_224> + 'static,
    Sha512_256Driver: Hmac<Sha512_256> + 'static,
    Sha512Driver: Hmac<Sha512> + 'static,
    Sha3_224Driver: Hmac<Sha3_224> + 'static,
    Sha3_256Driver: Hmac<Sha3_256> + 'static,
    Sha3_384Driver: Hmac<Sha3_384> + 'static,
    Sha3_512Driver: Hmac<Sha3_512> + 'static,
    Sm3Driver: Hmac<Sm3> + 'static,
> {
    Md5(DriverMutexRef<Md5Driver>),
    Sha1(DriverMutexRef<Sha1Driver>),
    Sha224(DriverMutexRef<Sha224Driver>),
    Sha256(DriverMutexRef<Sha256Driver>),
    Sha384(DriverMutexRef<Sha384Driver>),
    Sha512_224(DriverMutexRef<Sha512_224Driver>),
    Sha512_256(DriverMutexRef<Sha512_256Driver>),
    Sha512(DriverMutexRef<Sha512Driver>),
    Sha3_224(DriverMutexRef<Sha3_224Driver>),
    Sha3_256(DriverMutexRef<Sha3_256Driver>),
    Sha3_384(DriverMutexRef<Sha3_384Driver>),
    Sha3_512(DriverMutexRef<Sha3_512Driver>),
    Sm3(DriverMutexRef<Sm3Driver>),
}

impl<
    Md5Driver: Hmac<Md5>,
    Sha1Driver: Hmac<Sha1>,
    Sha224Driver: Hmac<Sha224>,
    Sha256Driver: Hmac<Sha256>,
    Sha384Driver: Hmac<Sha384>,
    Sha512_224Driver: Hmac<Sha512_224>,
    Sha512_256Driver: Hmac<Sha512_256>,
    Sha512Driver: Hmac<Sha512>,
    Sha3_224Driver: Hmac<Sha3_224>,
    Sha3_256Driver: Hmac<Sha3_256>,
    Sha3_384Driver: Hmac<Sha3_384>,
    Sha3_512Driver: Hmac<Sha3_512>,
    Sm3Driver: Hmac<Sm3>,
>
    ActiveDriver<
        Md5Driver,
        Sha1Driver,
        Sha224Driver,
        Sha256Driver,
        Sha384Driver,
        Sha512_224Driver,
        Sha512_256Driver,
        Sha512Driver,
        Sha3_224Driver,
        Sha3_256Driver,
        Sha3_384Driver,
        Sha3_512Driver,
        Sm3Driver,
    >
{
    /// Drop the guard, releasing the peripheral to the next mutex client.
    fn release(self) {
        match self {
            Self::Md5(guard) => drop(guard),
            Self::Sha1(guard) => drop(guard),
            Self::Sha224(guard) => drop(guard),
            Self::Sha256(guard) => drop(guard),
            Self::Sha384(guard) => drop(guard),
            Self::Sha512_224(guard) => drop(guard),
            Self::Sha512_256(guard) => drop(guard),
            Self::Sha512(guard) => drop(guard),
            Self::Sha3_224(guard) => drop(guard),
            Self::Sha3_256(guard) => drop(guard),
            Self::Sha3_384(guard) => drop(guard),
            Self::Sha3_512(guard) => drop(guard),
            Self::Sm3(guard) => drop(guard),
        }
    }
}

fn begin<AlgorithmType: DigestAlgorithm, Driver: Hmac<AlgorithmType> + 'static>(
    resource: DriverMutexAny,
    client: &'static dyn HmacClient<AlgorithmType, Driver::Sink>,
    request: &Cell<Option<Request>>,
) -> Result<DriverMutexRef<Driver>, ErrorCode> {
    let driver = resource
        .downcast::<Driver>()
        .map_err(|_| ErrorCode::INVAL)?;
    let mut active = request.get().ok_or(ErrorCode::FAIL)?;
    active.key_reads_left = Driver::NUM_KEY_READS;
    request.set(Some(active));
    driver.set_client(client);
    driver.authorize(active.input_len, active.key_len)?;
    Ok(driver)
}

/// One HMAC syscall interface spanning independent or shared peripherals.
pub struct HmacDriver<
    Md5Driver: Hmac<Md5> + 'static = UnavailableHmac,
    Sha1Driver: Hmac<Sha1> + 'static = UnavailableHmac,
    Sha224Driver: Hmac<Sha224> + 'static = UnavailableHmac,
    Sha256Driver: Hmac<Sha256> + 'static = UnavailableHmac,
    Sha384Driver: Hmac<Sha384> + 'static = UnavailableHmac,
    Sha512_224Driver: Hmac<Sha512_224> + 'static = UnavailableHmac,
    Sha512_256Driver: Hmac<Sha512_256> + 'static = UnavailableHmac,
    Sha512Driver: Hmac<Sha512> + 'static = UnavailableHmac,
    Sha3_224Driver: Hmac<Sha3_224> + 'static = UnavailableHmac,
    Sha3_256Driver: Hmac<Sha3_256> + 'static = UnavailableHmac,
    Sha3_384Driver: Hmac<Sha3_384> + 'static = UnavailableHmac,
    Sha3_512Driver: Hmac<Sha3_512> + 'static = UnavailableHmac,
    Sm3Driver: Hmac<Sm3> + 'static = UnavailableHmac,
> {
    apps: HmacGrant,
    md5: Slot<Md5Driver>,
    sha1: Slot<Sha1Driver>,
    sha224: Slot<Sha224Driver>,
    sha256: Slot<Sha256Driver>,
    sha384: Slot<Sha384Driver>,
    sha512_224: Slot<Sha512_224Driver>,
    sha512_256: Slot<Sha512_256Driver>,
    sha512: Slot<Sha512Driver>,
    sha3_224: Slot<Sha3_224Driver>,
    sha3_256: Slot<Sha3_256Driver>,
    sha3_384: Slot<Sha3_384Driver>,
    sha3_512: Slot<Sha3_512Driver>,
    sm3: Slot<Sm3Driver>,
    request: Cell<Option<Request>>,
    active: MapCell<
        ActiveDriver<
            Md5Driver,
            Sha1Driver,
            Sha224Driver,
            Sha256Driver,
            Sha384Driver,
            Sha512_224Driver,
            Sha512_256Driver,
            Sha512Driver,
            Sha3_224Driver,
            Sha3_256Driver,
            Sha3_384Driver,
            Sha3_512Driver,
            Sm3Driver,
        >,
    >,
}

impl<
    Md5Driver: Hmac<Md5> + 'static,
    Sha1Driver: Hmac<Sha1> + 'static,
    Sha224Driver: Hmac<Sha224> + 'static,
    Sha256Driver: Hmac<Sha256> + 'static,
    Sha384Driver: Hmac<Sha384> + 'static,
    Sha512_224Driver: Hmac<Sha512_224> + 'static,
    Sha512_256Driver: Hmac<Sha512_256> + 'static,
    Sha512Driver: Hmac<Sha512> + 'static,
    Sha3_224Driver: Hmac<Sha3_224> + 'static,
    Sha3_256Driver: Hmac<Sha3_256> + 'static,
    Sha3_384Driver: Hmac<Sha3_384> + 'static,
    Sha3_512Driver: Hmac<Sha3_512> + 'static,
    Sm3Driver: Hmac<Sm3> + 'static,
>
    HmacDriver<
        Md5Driver,
        Sha1Driver,
        Sha224Driver,
        Sha256Driver,
        Sha384Driver,
        Sha512_224Driver,
        Sha512_256Driver,
        Sha512Driver,
        Sha3_224Driver,
        Sha3_256Driver,
        Sha3_384Driver,
        Sha3_512Driver,
        Sm3Driver,
    >
{
    /// Create the capsule with optional per-algorithm mutexes.
    ///
    /// Call [`Self::register`] after placing the capsule in static memory.
    pub fn new(
        apps: HmacGrant,
        md5: Option<&'static DriverMutex<Md5Driver>>,
        sha1: Option<&'static DriverMutex<Sha1Driver>>,
        sha224: Option<&'static DriverMutex<Sha224Driver>>,
        sha256: Option<&'static DriverMutex<Sha256Driver>>,
        sha384: Option<&'static DriverMutex<Sha384Driver>>,
        sha512_224: Option<&'static DriverMutex<Sha512_224Driver>>,
        sha512_256: Option<&'static DriverMutex<Sha512_256Driver>>,
        sha512: Option<&'static DriverMutex<Sha512Driver>>,
        sha3_224: Option<&'static DriverMutex<Sha3_224Driver>>,
        sha3_256: Option<&'static DriverMutex<Sha3_256Driver>>,
        sha3_384: Option<&'static DriverMutex<Sha3_384Driver>>,
        sha3_512: Option<&'static DriverMutex<Sha3_512Driver>>,
        sm3: Option<&'static DriverMutex<Sm3Driver>>,
    ) -> Self {
        Self {
            apps,
            md5: Slot::new(md5),
            sha1: Slot::new(sha1),
            sha224: Slot::new(sha224),
            sha256: Slot::new(sha256),
            sha384: Slot::new(sha384),
            sha512_224: Slot::new(sha512_224),
            sha512_256: Slot::new(sha512_256),
            sha512: Slot::new(sha512),
            sha3_224: Slot::new(sha3_224),
            sha3_256: Slot::new(sha3_256),
            sha3_384: Slot::new(sha3_384),
            sha3_512: Slot::new(sha3_512),
            sm3: Slot::new(sm3),
            request: Cell::new(None),
            active: MapCell::empty(),
        }
    }

    /// Register once with every configured mutex. Returns NOMEM if a mutex
    /// has no client capacity; earlier registrations remain installed.
    pub fn register(&'static self) -> Result<(), ErrorCode> {
        let client: &'static dyn DriverMutexClient = self;
        self.md5.register(client)?;
        self.sha1.register(client)?;
        self.sha224.register(client)?;
        self.sha256.register(client)?;
        self.sha384.register(client)?;
        self.sha512_224.register(client)?;
        self.sha512_256.register(client)?;
        self.sha512.register(client)?;
        self.sha3_224.register(client)?;
        self.sha3_256.register(client)?;
        self.sha3_384.register(client)?;
        self.sha3_512.register(client)?;
        self.sm3.register(client)?;
        Ok(())
    }

    fn start(&self, processid: ProcessId, algorithm: Algorithm) -> Result<(), ErrorCode> {
        let supported = match algorithm {
            Algorithm::Md5 => self.md5.mutex.is_some(),
            Algorithm::Sha1 => self.sha1.mutex.is_some(),
            Algorithm::Sha224 => self.sha224.mutex.is_some(),
            Algorithm::Sha256 => self.sha256.mutex.is_some(),
            Algorithm::Sha384 => self.sha384.mutex.is_some(),
            Algorithm::Sha512_224 => self.sha512_224.mutex.is_some(),
            Algorithm::Sha512_256 => self.sha512_256.mutex.is_some(),
            Algorithm::Sha512 => self.sha512.mutex.is_some(),
            Algorithm::Sha3_224 => self.sha3_224.mutex.is_some(),
            Algorithm::Sha3_256 => self.sha3_256.mutex.is_some(),
            Algorithm::Sha3_384 => self.sha3_384.mutex.is_some(),
            Algorithm::Sha3_512 => self.sha3_512.mutex.is_some(),
            Algorithm::Sm3 => self.sm3.mutex.is_some(),
        };
        if !supported {
            return Err(ErrorCode::NOSUPPORT);
        }
        if self.request.get().is_some() {
            return Err(ErrorCode::BUSY);
        }
        let (input_len, key_len) = self
            .apps
            .enter(processid, |_, buffers| {
                let output = buffers
                    .get_readwrite_processbuffer(rw_allow::OUTPUT)
                    .map_err(|_| ErrorCode::RESERVE)?;
                if output.len() < algorithm.digest_len() {
                    return Err(ErrorCode::SIZE);
                }
                let key = buffers
                    .get_readonly_processbuffer(ro_allow::KEY)
                    .map_err(|_| ErrorCode::RESERVE)?;
                let input = buffers
                    .get_readonly_processbuffer(ro_allow::INPUT)
                    .map_err(|_| ErrorCode::RESERVE)?;
                Ok((input.len(), key.len()))
            })
            .map_err(ErrorCode::from)??;

        self.request.set(Some(Request {
            processid,
            algorithm,
            input_len,
            input_offset: 0,
            key_len,
            key_offset: 0,
            key_reads_left: 0,
            written: false,
        }));
        let result = match algorithm {
            Algorithm::Md5 => self.md5.request(),
            Algorithm::Sha1 => self.sha1.request(),
            Algorithm::Sha224 => self.sha224.request(),
            Algorithm::Sha256 => self.sha256.request(),
            Algorithm::Sha384 => self.sha384.request(),
            Algorithm::Sha512_224 => self.sha512_224.request(),
            Algorithm::Sha512_256 => self.sha512_256.request(),
            Algorithm::Sha512 => self.sha512.request(),
            Algorithm::Sha3_224 => self.sha3_224.request(),
            Algorithm::Sha3_256 => self.sha3_256.request(),
            Algorithm::Sha3_384 => self.sha3_384.request(),
            Algorithm::Sha3_512 => self.sha3_512.request(),
            Algorithm::Sm3 => self.sm3.request(),
        };
        if result.is_err() {
            self.request.set(None);
        }
        result
    }

    /// Pass bytes `start..end` of read-only allow `allow` to `sink`.
    ///
    /// Returns the number of bytes the sink absorbed, which is between one
    /// and `end - start`.
    fn absorb_from<S: HmacSink>(
        &self,
        processid: ProcessId,
        allow: usize,
        start: usize,
        end: usize,
        sink: &S,
    ) -> Result<usize, ErrorCode> {
        self.apps
            .enter(processid, |_, buffers| {
                buffers
                    .get_readonly_processbuffer(allow)
                    .map_err(|_| ErrorCode::RESERVE)?
                    .enter(|source| {
                        let src = source
                            .iter()
                            .as_slice()
                            .get(start..end)
                            .ok_or(ErrorCode::SIZE)?;
                        let n = sink.absorb(src);
                        if n == 0 || n > end - start {
                            return Err(ErrorCode::SIZE);
                        }
                        Ok(n)
                    })
                    .map_err(|_| ErrorCode::RESERVE)?
            })
            .map_err(ErrorCode::from)?
    }

    fn read_input<S: HmacSink>(&self, sink: &S) -> Result<usize, ErrorCode> {
        let mut request = self.request.get().ok_or(ErrorCode::OFF)?;
        if request.input_offset == request.input_len {
            return Err(ErrorCode::ALREADY);
        }
        let n = self.absorb_from(
            request.processid,
            ro_allow::INPUT,
            request.input_offset,
            request.input_len,
            sink,
        )?;
        request.input_offset += n;
        self.request.set(Some(request));
        Ok(n)
    }

    /// Supply the next part of the key.
    fn read_key<S: HmacSink>(&self, sink: &S) -> Result<usize, ErrorCode> {
        let mut request = self.request.get().ok_or(ErrorCode::OFF)?;
        if request.key_offset == request.key_len || request.key_reads_left == 0 {
            return Err(ErrorCode::ALREADY);
        }
        let n = self.absorb_from(
            request.processid,
            ro_allow::KEY,
            request.key_offset,
            request.key_len,
            sink,
        )?;
        request.key_offset += n;
        if request.key_offset == request.key_len {
            request.key_offset = 0;
            request.key_reads_left -= 1;
        }
        self.request.set(Some(request));
        Ok(n)
    }

    fn write(&self, hmac: &[u8]) -> Result<(), ErrorCode> {
        let mut request = self.request.get().ok_or(ErrorCode::OFF)?;
        if request.written || request.input_offset != request.input_len {
            return Err(ErrorCode::FAIL);
        }
        if hmac.len() != request.algorithm.digest_len() {
            return Err(ErrorCode::SIZE);
        }
        self.apps
            .enter(request.processid, |_, buffers| {
                buffers
                    .get_readwrite_processbuffer(rw_allow::OUTPUT)
                    .map_err(|_| ErrorCode::RESERVE)?
                    .mut_enter(|output| {
                        if output.len() < hmac.len() {
                            return Err(ErrorCode::SIZE);
                        }
                        output[..hmac.len()].copy_from_slice_or_err(hmac)
                    })
                    .map_err(|_| ErrorCode::RESERVE)?
            })
            .map_err(ErrorCode::from)??;
        request.written = true;
        self.request.set(Some(request));
        Ok(())
    }

    fn finish(&self, result: Result<(), ErrorCode>) {
        let request = self.request.take();
        self.active.take().map(ActiveDriver::release);
        if let Some(request) = request {
            let result = result.and(if request.written {
                Ok(())
            } else {
                Err(ErrorCode::FAIL)
            });
            let length = if result.is_ok() {
                request.algorithm.digest_len()
            } else {
                0
            };
            let _ = self.apps.enter(request.processid, |_, buffers| {
                let _ = buffers.schedule_upcall(upcall::DONE, (into_statuscode(result), length, 0));
            });
        }
    }
}

impl<
    Md5Driver: Hmac<Md5> + 'static,
    Sha1Driver: Hmac<Sha1> + 'static,
    Sha224Driver: Hmac<Sha224> + 'static,
    Sha256Driver: Hmac<Sha256> + 'static,
    Sha384Driver: Hmac<Sha384> + 'static,
    Sha512_224Driver: Hmac<Sha512_224> + 'static,
    Sha512_256Driver: Hmac<Sha512_256> + 'static,
    Sha512Driver: Hmac<Sha512> + 'static,
    Sha3_224Driver: Hmac<Sha3_224> + 'static,
    Sha3_256Driver: Hmac<Sha3_256> + 'static,
    Sha3_384Driver: Hmac<Sha3_384> + 'static,
    Sha3_512Driver: Hmac<Sha3_512> + 'static,
    Sm3Driver: Hmac<Sm3> + 'static,
> SyscallDriver
    for HmacDriver<
        Md5Driver,
        Sha1Driver,
        Sha224Driver,
        Sha256Driver,
        Sha384Driver,
        Sha512_224Driver,
        Sha512_256Driver,
        Sha512Driver,
        Sha3_224Driver,
        Sha3_256Driver,
        Sha3_384Driver,
        Sha3_512Driver,
        Sm3Driver,
    >
{
    fn command(
        &self,
        command_num: usize,
        algorithm: usize,
        _unused: usize,
        processid: ProcessId,
    ) -> CommandReturn {
        match command_num {
            0 => CommandReturn::success(),
            1 => Algorithm::try_from(algorithm)
                .and_then(|algorithm| self.start(processid, algorithm))
                .into(),
            _ => CommandReturn::failure(ErrorCode::NOSUPPORT),
        }
    }

    fn allocate_grant(&self, processid: ProcessId) -> Result<(), kernel::process::Error> {
        self.apps.enter(processid, |_, _| {})
    }
}

impl<
    Md5Driver: Hmac<Md5> + 'static,
    Sha1Driver: Hmac<Sha1> + 'static,
    Sha224Driver: Hmac<Sha224> + 'static,
    Sha256Driver: Hmac<Sha256> + 'static,
    Sha384Driver: Hmac<Sha384> + 'static,
    Sha512_224Driver: Hmac<Sha512_224> + 'static,
    Sha512_256Driver: Hmac<Sha512_256> + 'static,
    Sha512Driver: Hmac<Sha512> + 'static,
    Sha3_224Driver: Hmac<Sha3_224> + 'static,
    Sha3_256Driver: Hmac<Sha3_256> + 'static,
    Sha3_384Driver: Hmac<Sha3_384> + 'static,
    Sha3_512Driver: Hmac<Sha3_512> + 'static,
    Sm3Driver: Hmac<Sm3> + 'static,
> DriverMutexClient
    for HmacDriver<
        Md5Driver,
        Sha1Driver,
        Sha224Driver,
        Sha256Driver,
        Sha384Driver,
        Sha512_224Driver,
        Sha512_256Driver,
        Sha512Driver,
        Sha3_224Driver,
        Sha3_256Driver,
        Sha3_384Driver,
        Sha3_512Driver,
        Sm3Driver,
    >
{
    fn ready(&'static self, resource: DriverMutexAny) {
        let Some(request) = self.request.get() else {
            return;
        };
        // Do not start the peripheral for a process that has exited.
        let result = self
            .apps
            .enter(request.processid, |_, _| ())
            .map_err(ErrorCode::from);
        if let Err(error) = result {
            drop(resource);
            self.finish(Err(error));
            return;
        }
        let result = match request.algorithm {
            Algorithm::Md5 => {
                begin::<Md5, Md5Driver>(resource, self, &self.request).map(ActiveDriver::Md5)
            }
            Algorithm::Sha1 => {
                begin::<Sha1, Sha1Driver>(resource, self, &self.request).map(ActiveDriver::Sha1)
            }
            Algorithm::Sha224 => begin::<Sha224, Sha224Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha224),
            Algorithm::Sha256 => begin::<Sha256, Sha256Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha256),
            Algorithm::Sha384 => begin::<Sha384, Sha384Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha384),
            Algorithm::Sha512_224 => {
                begin::<Sha512_224, Sha512_224Driver>(resource, self, &self.request)
                    .map(ActiveDriver::Sha512_224)
            }
            Algorithm::Sha512_256 => {
                begin::<Sha512_256, Sha512_256Driver>(resource, self, &self.request)
                    .map(ActiveDriver::Sha512_256)
            }
            Algorithm::Sha512 => begin::<Sha512, Sha512Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha512),
            Algorithm::Sha3_224 => begin::<Sha3_224, Sha3_224Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha3_224),
            Algorithm::Sha3_256 => begin::<Sha3_256, Sha3_256Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha3_256),
            Algorithm::Sha3_384 => begin::<Sha3_384, Sha3_384Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha3_384),
            Algorithm::Sha3_512 => begin::<Sha3_512, Sha3_512Driver>(resource, self, &self.request)
                .map(ActiveDriver::Sha3_512),
            Algorithm::Sm3 => {
                begin::<Sm3, Sm3Driver>(resource, self, &self.request).map(ActiveDriver::Sm3)
            }
        };
        match result {
            Ok(driver) => {
                self.active.replace(driver);
            }
            Err(error) => self.finish(Err(error)),
        }
    }
}

impl<
    AlgorithmType: DigestAlgorithm,
    S: HmacSink,
    Md5Driver: Hmac<Md5> + 'static,
    Sha1Driver: Hmac<Sha1> + 'static,
    Sha224Driver: Hmac<Sha224> + 'static,
    Sha256Driver: Hmac<Sha256> + 'static,
    Sha384Driver: Hmac<Sha384> + 'static,
    Sha512_224Driver: Hmac<Sha512_224> + 'static,
    Sha512_256Driver: Hmac<Sha512_256> + 'static,
    Sha512Driver: Hmac<Sha512> + 'static,
    Sha3_224Driver: Hmac<Sha3_224> + 'static,
    Sha3_256Driver: Hmac<Sha3_256> + 'static,
    Sha3_384Driver: Hmac<Sha3_384> + 'static,
    Sha3_512Driver: Hmac<Sha3_512> + 'static,
    Sm3Driver: Hmac<Sm3> + 'static,
> HmacClient<AlgorithmType, S>
    for HmacDriver<
        Md5Driver,
        Sha1Driver,
        Sha224Driver,
        Sha256Driver,
        Sha384Driver,
        Sha512_224Driver,
        Sha512_256Driver,
        Sha512Driver,
        Sha3_224Driver,
        Sha3_256Driver,
        Sha3_384Driver,
        Sha3_512Driver,
        Sm3Driver,
    >
{
    fn read_input(&self, sink: &S) -> Result<usize, ErrorCode> {
        self.read_input(sink)
    }

    fn read_key(&self, sink: &S) -> Result<usize, ErrorCode> {
        self.read_key(sink)
    }

    fn write_digest(&self, hmac: &AlgorithmType::Output) -> Result<(), ErrorCode> {
        self.write(hmac.as_ref())
    }

    fn authorization_done(&self, result: Result<(), ErrorCode>) {
        self.finish(result);
    }
}
