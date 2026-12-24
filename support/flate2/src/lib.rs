// SPDX-License-Identifier: Apache-2.0
//! Reads gzip files. solidcore's tests keep their fixtures in them, and use [`read::GzDecoder`] of the
//! Rust crate flate2, so this has the same name and shape. The kernel itself doesn't use it.
//!
//! The formats are those of RFC 1951 (deflate) and RFC 1952 (gzip).

mod inflate;

pub mod read {
    //! Decoders that wrap a reader.

    use std::io::{Error, ErrorKind, Read, Result};

    /// Reads what a gzip file with one member holds.
    ///
    /// The first read takes in and unpacks the whole file, and checks its length and checksum.
    pub struct GzDecoder<R> {
        reader: R,
        unpacked: Option<Vec<u8>>,
        at: usize,
    }

    impl<R> GzDecoder<R> {
        /// A decoder of the gzip file that `reader` gives.
        pub fn new(reader: R) -> GzDecoder<R> {
            GzDecoder { reader, unpacked: None, at: 0 }
        }
    }

    impl<R: Read> Read for GzDecoder<R> {
        fn read(&mut self, into: &mut [u8]) -> Result<usize> {
            if self.unpacked.is_none() {
                let mut packed = Vec::new();
                self.reader.read_to_end(&mut packed)?;
                let unpacked = crate::inflate::gunzip(&packed)
                    .ok_or_else(|| Error::new(ErrorKind::InvalidInput, "invalid gzip data"))?;
                self.unpacked = Some(unpacked);
            }
            let rest = self.unpacked.as_deref().and_then(|all| all.get(self.at..)).unwrap_or_default();
            let count = rest.len().min(into.len());
            for (to, from) in into.iter_mut().zip(rest) {
                *to = *from;
            }
            self.at += count;
            Ok(count)
        }
    }
}
