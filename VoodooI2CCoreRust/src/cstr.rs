//! The NUL terminated strings that C passes in: the only place that reads them.

use core::ffi::{c_char, CStr};
use core::marker::PhantomData;
use core::ptr::NonNull;

/// A `const char*` argument (`Option<CArg>` when it may be NULL). The field is private: a value comes from C, whose
/// headers require a NUL terminated string, or from a `&CStr`.
#[repr(transparent)]
#[derive(Clone, Copy)]
pub struct CArg<'a>(NonNull<c_char>, PhantomData<&'a CStr>);

impl<'a> CArg<'a> {
    /// The string without its NUL
    pub fn bytes(self) -> &'a [u8] {
        // SAFETY: see the type
        unsafe { CStr::from_ptr(self.0.as_ptr()) }.to_bytes()
    }
}

impl<'a> From<&'a CStr> for CArg<'a> {
    fn from(string: &'a CStr) -> Self {
        CArg(NonNull::from(string).cast(), PhantomData)
    }
}
