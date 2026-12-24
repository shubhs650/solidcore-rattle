// SPDX-License-Identifier: Apache-2.0
//! Files that zlib packed, one for each kind of block.

use flate2::read::GzDecoder;
use std::io::Read;

fn unpack(packed: &[u8]) -> Result<Vec<u8>, std::io::ErrorKind> {
    let mut all = Vec::new();
    GzDecoder::new(packed).read_to_end(&mut all).map_err(|error| error.kind())?;
    Ok(all)
}

const FIXED: &[u8] = &[31,139,8,0,0,0,0,0,0,255,43,206,207,201,76,73,206,47,74,85,40,198,100,233,40,36,42,36,233,22,165,22,40,100,167,22,229,165,230,88,99,83,68,69,229,0,84,116,7,86,141,0,0,0];

/// With a name in its header.
const DYNAMIC: &[u8] = &[31,139,8,8,0,0,0,0,0,255,120,46,106,115,111,110,0,83,80,183,137,215,207,139,10,137,41,50,77,119,51,214,51,247,43,118,85,45,41,168,50,12,215,202,137,142,72,174,113,42,143,244,116,15,206,53,201,242,181,179,245,74,213,77,241,176,178,242,72,209,77,245,178,181,243,205,50,201,13,118,247,140,44,119,170,73,142,136,206,209,10,55,172,42,40,81,117,45,246,51,215,51,118,75,55,45,138,9,137,202,211,143,183,81,87,24,62,22,0,0,169,74,191,128,44,1,0,0];

#[test]
fn a_stored_block() {
    let packed: &[u8] = &[31,139,8,0,0,0,0,0,0,255,1,6,0,249,255,115,116,111,114,101,100,11,249,67,86,6,0,0,0];
    assert_eq!(unpack(packed).unwrap(), b"stored");
}

#[test]
fn a_block_with_the_fixed_codes_and_overlapping_copies() {
    let text = "solidcore solidcore solidcore, a b-rep kernel; ".repeat(3);
    assert_eq!(unpack(FIXED).unwrap(), text.as_bytes());
}

#[test]
fn a_block_with_codes_of_its_own() {
    let expected: Vec<u8> = (0..300u32).map(|i| (i * i * 7 % 97 + 32) as u8).collect();
    assert_eq!(unpack(DYNAMIC).unwrap(), expected);
}

#[test]
fn a_damaged_or_shortened_file_is_an_error() {
    for at in [0, 12, 20, FIXED.len() - 6, FIXED.len() - 1] {
        let mut packed = FIXED.to_vec();
        packed[at] ^= 0x10;
        assert!(unpack(&packed).is_err(), "byte {at}");
    }
    for length in [0, 5, 15, FIXED.len() - 1] {
        assert!(unpack(&FIXED[..length]).is_err(), "{length} bytes");
    }
}

#[test]
fn what_the_encoder_writes_is_read_back() {
    use std::io::{Read, Write};
    for length in [0, 1, 0xffff, 0x10000, 200_000] {
        let data: Vec<u8> = (0..length).map(|at: usize| (at * at % 251) as u8).collect();
        let mut encoder = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        encoder.write_all(&data).unwrap();
        let file = encoder.finish().unwrap();
        let mut back = Vec::new();
        flate2::read::GzDecoder::new(file.as_slice()).read_to_end(&mut back).unwrap();
        assert!(back == data, "{length} bytes");
    }
}
