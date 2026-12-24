// SPDX-License-Identifier: Apache-2.0
//! Reads gzip files, and writes them without compressing. solidcore's tests keep their fixtures in them, and
//! use [`read::GzDecoder`] and [`write::GzEncoder`] of the Rust crate flate2, so these have the same names and
//! shapes. The kernel itself doesn't use them.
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

/// How hard to compress. The encoder here never does, so it has only the default.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Compression;

pub mod write {
    //! Encoders that wrap a writer.

    use crate::Compression;
    use std::io::{Result, Write};

    /// Writes a gzip file with one member, whose blocks are stored as they are.
    ///
    /// All of it is written by [`GzEncoder::finish`].
    pub struct GzEncoder<W: Write> {
        writer: W,
        data: Vec<u8>,
    }

    impl<W: Write> GzEncoder<W> {
        pub fn new(writer: W, _level: Compression) -> GzEncoder<W> {
            GzEncoder { writer, data: Vec::new() }
        }

        /// Writes the file, and gives the writer back.
        pub fn finish(mut self) -> Result<W> {
            self.writer.write_all(&crate::inflate::gzip(&self.data))?;
            self.writer.flush()?;
            Ok(self.writer)
        }
    }

    impl<W: Write> Write for GzEncoder<W> {
        fn write(&mut self, data: &[u8]) -> Result<usize> {
            self.data.extend_from_slice(data);
            Ok(data.len())
        }

        fn flush(&mut self) -> Result<()> {
            Ok(())
        }
    }
}
