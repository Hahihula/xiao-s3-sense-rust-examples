//! A flash-resident CA bundle, and the Mbed TLS verification callback that
//! consumes it.
//!
//! The trust store is a bundle in esp-idf's `x509_crt_bundle` binary format -
//! the same format esp-idf firmware uses for `CONFIG_MBEDTLS_CERTIFICATE_BUNDLE`.
//! Each root contributes only its DER-encoded subject Name and
//! SubjectPublicKeyInfo, so the whole Mozilla trust store fits in about 54 KiB
//! of flash and no RAM at all: a handshake binary-searches the roots directly
//! in flash and materialises only the one public key the peer's chain needs.
//!
//! The bundle is *generated*, not hand-written: it is the Mozilla CA list
//! converted with esp-idf's `gen_crt_bundle.py`, taken over (with this module)
//! from the M5Stack AtomS3R Rust examples.
//!
//! The callback follows esp-idf's `esp_crt_verify_callback`. Mbed TLS still
//! runs its standard chain verification (signatures, hostname, profile, and
//! the validity dates, which needs a wall clock: `crate::https` hooks one in
//! from NTP; without one Mbed TLS skips the dates); the callback only intervenes when a certificate's sole problem is
//! an untrusted issuer, which is what the placeholder CA chain installed
//! alongside the callback reports for the self-signed top of the peer chain.
//! Any other verdict, an expired certificate included, stands exactly as
//! Mbed TLS judged it. Trust is then
//! established by finding a root in the store whose subject Name equals that
//! certificate's issuer Name and verifying the certificate's signature with
//! the root's public key.
//!
//! Note what that means for cross-signed chains: the root the callback has to
//! carry is the one that signed the chain top the server actually sent, which
//! can differ from the root a parsed `ca_chain` would use (Mbed TLS completes
//! a chain by matching an intermediate's issuer against the trust store, so a
//! cross-signed variant is never reached). Because the bundle holds *every*
//! root, that case needs no special handling here.
//!
//! Wire format (all integers little-endian, as produced by esp-idf's
//! `gen_crt_bundle.py`):
//!
//! ```text
//! [u32 offset] * count      // offsets of the entries, ascending with the sorted Names
//! entry: [u16 name_len][u16 key_len][Name DER][SubjectPublicKeyInfo DER]
//! ```
//!
//! There is no explicit count field: the first offset is the size of the
//! offset index itself, so `count = offsets[0] / 4`.

#[cfg(target_arch = "xtensa")]
use core::ffi::{c_int, c_void};

/// Minimum size: one offset entry plus one entry header.
const OFFSET_LEN: usize = 4;
const ENTRY_HEADER_LEN: usize = 4;

/// The generated trust store: every root of the Mozilla CA store, in the
/// compact `x509_crt_bundle` format.
pub const CA_BUNDLE: &[u8] = include_bytes!("certs/ca-bundle.bin");

/// A validated view over a flash-resident CA bundle. Holds no state beyond
/// the slice, so it is zero-cost to create and copy.
pub struct CaBundle<'a> {
    data: &'a [u8],
    count: usize,
}

impl<'a> CaBundle<'a> {
    /// Validate the layout without allocating: the first offset must be a
    /// non-zero multiple of 4, every indexed offset must match a sequential
    /// walk of the entry region, the Names must be sorted (the binary-search
    /// precondition), and the walk must consume the buffer exactly.
    pub fn new(data: &'a [u8]) -> Result<Self, &'static str> {
        if data.len() < OFFSET_LEN {
            return Err("CA bundle too small");
        }
        // The first offset doubles as the index size, hence the entry count.
        let index_end = read_u32(data, 0) as usize;
        if index_end == 0 || !index_end.is_multiple_of(OFFSET_LEN) {
            return Err("CA bundle index invalid");
        }
        let count = index_end / OFFSET_LEN;
        if count == 0 || index_end > data.len() {
            return Err("CA bundle empty index");
        }
        let bundle = Self { data, count };
        let mut offset = index_end;
        let mut previous: Option<&[u8]> = None;
        for index in 0..count {
            if offset != bundle.entry_offset(index) {
                return Err("CA bundle index mismatch");
            }
            let (name, _, end) = bundle.entry(index).ok_or("CA bundle entry invalid")?;
            if let Some(previous) = previous
                && previous > name
            {
                return Err("CA bundle unsorted");
            }
            previous = Some(name);
            offset = end;
        }
        if offset != data.len() {
            return Err("CA bundle trailing bytes");
        }
        Ok(bundle)
    }

    /// The number of roots in the bundle.
    pub const fn len(&self) -> usize {
        self.count
    }

    /// Whether the bundle holds no roots.
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    fn entry_offset(&self, index: usize) -> usize {
        read_u32(self.data, index * OFFSET_LEN) as usize
    }

    /// `(Name, SubjectPublicKeyInfo, entry end)` for entry `index`, or
    /// `None` when the entry header or lengths run past the buffer.
    fn entry(&self, index: usize) -> Option<(&'a [u8], &'a [u8], usize)> {
        let data = self.data;
        let offset = self.entry_offset(index);
        // Checked arithmetic: a corrupted offset must not wrap on a 32-bit
        // target and slip past the bounds check.
        let header_end = offset.checked_add(ENTRY_HEADER_LEN)?;
        if header_end > data.len() {
            return None;
        }
        let name_len = read_u16(data, offset) as usize;
        let key_len = read_u16(data, offset + 2) as usize;
        let name_at = header_end;
        let key_at = name_at.checked_add(name_len)?;
        let end = key_at.checked_add(key_len)?;
        if end > data.len() {
            return None;
        }
        Some((&data[name_at..key_at], &data[key_at..end], end))
    }

    fn entry_name(&self, index: usize) -> Option<&'a [u8]> {
        self.entry(index).map(|(name, _, _)| name)
    }

    /// Every SubjectPublicKeyInfo whose subject Name equals `issuer`, in
    /// entry order. An empty iterator means no root signed the chain.
    pub fn lookup(&self, issuer: &[u8]) -> SpkiIter<'a, '_> {
        // Leftmost binary search over the sorted Names.
        let mut low = 0;
        let mut high = self.count;
        while low < high {
            let middle = (low + high) / 2;
            match self.entry_name(middle).unwrap_or(&[]).cmp(issuer) {
                core::cmp::Ordering::Less => low = middle + 1,
                _ => high = middle,
            }
        }
        let mut end = low;
        while end < self.count && self.entry_name(end).unwrap_or(&[]) == issuer {
            end += 1;
        }
        SpkiIter {
            bundle: self,
            next: low,
            end,
        }
    }
}

/// Iterator over the SubjectPublicKeyInfos of all entries matching a Name.
pub struct SpkiIter<'a, 'b> {
    bundle: &'b CaBundle<'a>,
    next: usize,
    end: usize,
}

impl<'a> Iterator for SpkiIter<'a, '_> {
    type Item = &'a [u8];

    fn next(&mut self) -> Option<Self::Item> {
        if self.next >= self.end {
            return None;
        }
        let (_, spki, _) = self.bundle.entry(self.next)?;
        self.next += 1;
        Some(spki)
    }
}

fn read_u16(data: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([data[at], data[at + 1]])
}

fn read_u32(data: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([data[at], data[at + 1], data[at + 2], data[at + 3]])
}

// ---------------------------------------------------------------------------
// The Mbed TLS verification callback
// ---------------------------------------------------------------------------

/// The Mbed TLS half of the module: it needs the C library, so it only
/// builds for the chip.
#[cfg(target_arch = "xtensa")]
mod sys {
    use super::{CaBundle, c_int, c_void};

    use mbedtls_rs::VerifyCallback;
    use mbedtls_rs::sys::*;

    impl<'a> CaBundle<'a> {
        /// The verification callback for this bundle, to be set as
        /// `ClientSessionConfig::verify_callback`.
        ///
        /// The returned callback borrows `self` through `p_ctx`: the bundle
        /// must stay alive, and be left alone, for as long as any session
        /// configured with it lives. A bundle over a `static` slice satisfies
        /// this trivially.
        pub fn verify_callback(&self) -> VerifyCallback {
            VerifyCallback {
                f: verify,
                p_ctx: self as *const _ as *mut c_void,
            }
        }
    }

    /// The sample verification callback.
    ///
    /// Returns `0` to keep Mbed TLS's verdict (accepting the certificate when
    /// `*flags` is left at zero, or keeping whatever problems Mbed TLS found
    /// otherwise), and `MBEDTLS_ERR_X509_FATAL_ERROR` to abort the handshake
    /// when no root in the bundle backs the certificate.
    unsafe extern "C" fn verify(
        p_ctx: *mut c_void,
        crt: *mut mbedtls_x509_crt,
        _depth: c_int,
        flags: *mut u32,
    ) -> c_int {
        // Mbed TLS passes `p_ctx` through untouched; treat it as the shared
        // borrow `verify_callback` handed out.
        let bundle = unsafe { &*(p_ctx as *const CaBundle<'_>) };
        let child = unsafe { &*crt };
        // A weak hash on a would-be trusted root is fine: acceptance is
        // decided by the actual signature check below. Any other problem
        // (expired, wrong hostname, bad signature...) is left as Mbed TLS
        // judged it.
        if unsafe { *flags } & !MBEDTLS_X509_BADCERT_BAD_MD != MBEDTLS_X509_BADCERT_NOT_TRUSTED {
            return 0;
        }
        let issuer =
            unsafe { core::slice::from_raw_parts(child.issuer_raw.p, child.issuer_raw.len) };
        for spki in bundle.lookup(issuer) {
            if unsafe { check_signature(child, spki) } {
                unsafe { *flags &= !MBEDTLS_X509_BADCERT_NOT_TRUSTED };
                return 0;
            }
        }
        MBEDTLS_ERR_X509_FATAL_ERROR as c_int
    }

    /// Whether `child`'s signature verifies with a root's SubjectPublicKeyInfo
    /// (esp-idf's `esp_crt_check_signature`): parse only that key (the
    /// transient allocation of a handshake), hash the child's TBSCertificate
    /// with the child's signature hash algorithm, and verify the child's
    /// signature.
    unsafe fn check_signature(child: &mbedtls_x509_crt, spki: &[u8]) -> bool {
        // A zeroed `mbedtls_x509_crt` is the state `mbedtls_x509_crt_init`
        // leaves behind; `mbedtls_x509_crt_free` releases whatever
        // `mbedtls_pk_parse_public_key` allocated into `pk`.
        let mut parent: mbedtls_x509_crt = unsafe { core::mem::zeroed() };
        unsafe { mbedtls_x509_crt_init(&mut parent) };
        let verified = unsafe { check_signature_inner(&mut parent, child, spki) };
        unsafe { mbedtls_x509_crt_free(&mut parent) };
        verified
    }

    unsafe fn check_signature_inner(
        parent: &mut mbedtls_x509_crt,
        child: &mbedtls_x509_crt,
        spki: &[u8],
    ) -> bool {
        if unsafe { mbedtls_pk_parse_public_key(&mut parent.pk, spki.as_ptr(), spki.len()) } != 0 {
            return false;
        }
        if unsafe { mbedtls_pk_can_do(&parent.pk, child.private_sig_pk) } == 0 {
            return false;
        }
        let md_info = unsafe { mbedtls_md_info_from_type(child.private_sig_md) };
        if md_info.is_null() {
            return false;
        }
        let mut hash = [0u8; MBEDTLS_MD_MAX_SIZE as usize];
        if unsafe { mbedtls_md(md_info, child.tbs.p, child.tbs.len, hash.as_mut_ptr()) } != 0 {
            return false;
        }
        // `private_sig_opts` carries the RSASSA-PSS parameters when the child
        // is signed with PSS.
        let verified = unsafe {
            mbedtls_pk_verify_ext(
                child.private_sig_pk,
                child.private_sig_opts as *const c_void,
                &mut parent.pk,
                child.private_sig_md,
                hash.as_ptr(),
                mbedtls_md_get_size(md_info) as usize,
                child.private_sig.p,
                child.private_sig.len,
            )
        };
        verified == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_generated_bundle_is_valid() {
        let bundle = CaBundle::new(CA_BUNDLE).expect("bundle layout");
        assert!(bundle.len() > 100, "expected the full Mozilla store");
        assert!(!bundle.is_empty());
    }

    #[test]
    fn the_bundle_fits_in_flash_not_ram() {
        // The point of the compact format: subject Name + SPKI only.
        assert!(
            CA_BUNDLE.len() < 64 * 1024,
            "bundle is {} bytes",
            CA_BUNDLE.len()
        );
    }

    #[test]
    fn a_lookup_for_an_unknown_issuer_finds_nothing() {
        let bundle = CaBundle::new(CA_BUNDLE).unwrap();
        assert_eq!(bundle.lookup(b"no such issuer").count(), 0);
    }

    #[test]
    fn a_lookup_finds_the_root_by_its_subject_name() {
        let bundle = CaBundle::new(CA_BUNDLE).unwrap();

        // "ISRG Root X1", DER-encoded as the subject Name of that root.
        // Take it from the bundle itself: find the entry whose Name decodes
        // to that string.
        let mut found = false;
        for index in 0..bundle.len() {
            let (name, spki, _) = bundle.entry(index).unwrap();
            if name.windows(9).any(|w| w == b"ISRG Root") {
                found = true;
                // The lookup by that exact Name must find this entry again.
                assert_eq!(bundle.lookup(name).count(), 1);
                assert!(!spki.is_empty());
                break;
            }
        }
        assert!(found, "the store should contain an ISRG root");
    }

    #[test]
    fn the_store_holds_the_roots_the_demo_needs() {
        let bundle = CaBundle::new(CA_BUNDLE).unwrap();

        // The HTTPS demo talks to httpbin.org, whose chain ends in the
        // cross-signed ISRG Root X2, itself signed by ISRG Root X1. Those two
        // are the only roots the demo's chain needs, so a store refresh that
        // dropped them would silently break the handshake - hence the check.
        for wanted in [b"ISRG Root X1".as_slice(), b"ISRG Root X2".as_slice()] {
            let present = (0..bundle.len()).any(|index| {
                bundle
                    .entry(index)
                    .is_some_and(|(name, _, _)| name.windows(wanted.len()).any(|w| w == wanted))
            });
            assert!(
                present,
                "the store should contain {:?}",
                core::str::from_utf8(wanted).unwrap()
            );
        }
    }

    #[test]
    fn a_truncated_bundle_is_rejected() {
        assert!(CaBundle::new(CA_BUNDLE).is_ok());
        assert!(CaBundle::new(&CA_BUNDLE[..8]).is_err());
        assert!(CaBundle::new(&CA_BUNDLE[..CA_BUNDLE.len() - 1]).is_err());
        assert!(CaBundle::new(&[]).is_err());
    }
}
