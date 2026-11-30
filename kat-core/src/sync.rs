//! Minimal `std::sync`-compatible primitives for the single-threaded firmware.
//!
//! KAT's keystore uses `RwLock`/`Mutex`/`OnceLock` because the desktop app is
//! multi-threaded (radio + UI). On the Cardputer-ADV the decode path is
//! cooperative/single-owner, so these are thin `UnsafeCell` wrappers that keep
//! the std API surface the ported code calls (`.read().unwrap()`,
//! `.write().unwrap()`, `.lock().unwrap()`, `OnceLock::get_or_init`). They are
//! `Sync` by assertion for the firmware's single-threaded use; a real build with
//! interrupts touching the keystore must swap these for `critical-section`.

use core::cell::UnsafeCell;
use core::ops::{Deref, DerefMut};

/// Mirrors `std::sync::PoisonError` enough for `lock().unwrap_or_else(|e| e.into_inner())`.
/// These primitives never poison (no panics-while-held in the firmware), so the error
/// branch is never taken; the type exists only so that call shape compiles.
pub struct PoisonError<G>(G);
impl<G> core::fmt::Debug for PoisonError<G> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("PoisonError(..)")
    }
}
impl<G> PoisonError<G> {
    pub fn into_inner(self) -> G {
        self.0
    }
    pub fn get_ref(&self) -> &G {
        &self.0
    }
}

pub struct RwLock<T> {
    inner: UnsafeCell<T>,
}
unsafe impl<T: Send> Sync for RwLock<T> {}
unsafe impl<T: Send> Send for RwLock<T> {}

pub struct ReadGuard<'a, T>(&'a T);
impl<T> Deref for ReadGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        self.0
    }
}
pub struct WriteGuard<'a, T>(&'a mut T);
impl<T> Deref for WriteGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        self.0
    }
}
impl<T> DerefMut for WriteGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        self.0
    }
}

impl<T> RwLock<T> {
    pub const fn new(v: T) -> Self {
        Self { inner: UnsafeCell::new(v) }
    }
    #[allow(clippy::result_unit_err)]
    pub fn read(&self) -> Result<ReadGuard<'_, T>, PoisonError<ReadGuard<'_, T>>> {
        Ok(ReadGuard(unsafe { &*self.inner.get() }))
    }
    #[allow(clippy::result_unit_err, clippy::mut_from_ref)]
    pub fn write(&self) -> Result<WriteGuard<'_, T>, PoisonError<WriteGuard<'_, T>>> {
        Ok(WriteGuard(unsafe { &mut *self.inner.get() }))
    }
}

pub struct Mutex<T> {
    inner: UnsafeCell<T>,
}
unsafe impl<T: Send> Sync for Mutex<T> {}
unsafe impl<T: Send> Send for Mutex<T> {}
impl<T> Mutex<T> {
    pub const fn new(v: T) -> Self {
        Self { inner: UnsafeCell::new(v) }
    }
    #[allow(clippy::result_unit_err, clippy::mut_from_ref)]
    pub fn lock(&self) -> Result<WriteGuard<'_, T>, PoisonError<WriteGuard<'_, T>>> {
        Ok(WriteGuard(unsafe { &mut *self.inner.get() }))
    }
}

pub struct OnceLock<T> {
    inner: UnsafeCell<Option<T>>,
}
unsafe impl<T: Send + Sync> Sync for OnceLock<T> {}
unsafe impl<T: Send> Send for OnceLock<T> {}
impl<T> OnceLock<T> {
    pub const fn new() -> Self {
        Self { inner: UnsafeCell::new(None) }
    }
    pub fn get(&self) -> Option<&T> {
        unsafe { (*self.inner.get()).as_ref() }
    }
    #[allow(clippy::result_unit_err)]
    pub fn set(&self, v: T) -> Result<(), T> {
        let slot = unsafe { &mut *self.inner.get() };
        if slot.is_some() {
            return Err(v);
        }
        *slot = Some(v);
        Ok(())
    }
    pub fn get_or_init<F: FnOnce() -> T>(&self, f: F) -> &T {
        let slot = unsafe { &mut *self.inner.get() };
        if slot.is_none() {
            *slot = Some(f());
        }
        slot.as_ref().unwrap()
    }
}
impl<T> Default for OnceLock<T> {
    fn default() -> Self {
        Self::new()
    }
}

/// Aliases for the std guard type names the ported code spells out in return types.
pub type RwLockReadGuard<'a, T> = ReadGuard<'a, T>;
pub type RwLockWriteGuard<'a, T> = WriteGuard<'a, T>;
pub type MutexGuard<'a, T> = WriteGuard<'a, T>;
